#include <Arduino.h> 
#include <WiFi.h>
#include <WebServer.h>
#include "soc/soc.h"           
#include "soc/rtc_cntl_reg.h"  

// liga desliga wifi
#define MODO_TUNING false

void iniciarWiFi();
void calibrarSensores();
int lerLinha();
void pararMotores();

// --- VARIÁVEIS DO PID ---
float Kp = 2.00; 
float Ki = 0.00; 
float Kd = 0.50; 

WebServer server(80);

const char PAGINA_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Telemetria PID</title>
  <style>
    body { font-family: Arial, sans-serif; text-align: center; background-color: #121212; color: white; margin-top: 20px; }
    .card { background-color: #1e1e1e; padding: 20px; margin: 10px; border-radius: 10px; }
    input[type=number] { width: 80px; padding: 10px; font-size: 18px; text-align: center; border-radius: 5px; border: none; }
    button { padding: 10px 20px; font-size: 18px; background-color: #00bcd4; color: white; border: none; border-radius: 5px; cursor: pointer; }
    h1 { color: #00bcd4; }
    .erro-display { font-size: 40px; font-weight: bold; color: #ff5252; }
  </style>
</head>
<body>
  <h1>Ajuste de PID</h1>
  <div class="card">
    <p>Erro Atual (Centro da Linha)</p>
    <p class="erro-display" id="erro">0</p>
  </div>
  <div class="card">
    <p>Kp: <input type="number" id="kp" step="0.01" value="0.05"></p>
    <p>Ki: <input type="number" id="ki" step="0.01" value="0.00"></p>
    <p>Kd: <input type="number" id="kd" step="0.01" value="0.50"></p>
    <br><br>
    <button onclick="enviarPID()">Salvar no Robô</button>
  </div>

  <script>
    function enviarPID() {
      var p = document.getElementById('kp').value;
      var i = document.getElementById('ki').value;
      var d = document.getElementById('kd').value;
      fetch('/setPID?p='+p+'&i='+i+'&d='+d);
      alert("Valores atualizados no robô!");
    }

    setInterval(function() {
      fetch('/getErro')
        .then(response => response.text())
        .then(erro => { document.getElementById('erro').innerText = erro; });
    }, 300);
  </script>
</body>
</html>
)rawliteral";

// --- MAPEAMENTO DOS PINOS ---
// LED de Status
const int PIN_LED = 2; // LED Azul embutido no ESP32

// Controle de Energia da Ponte H
const int PIN_STBY = 5;

// Motor Esquerdo (Canal A)
const int PIN_PWMA = 4; 
const int PIN_AIN2 = 16; 
const int PIN_AIN1 = 17;

// Motor Direito (Canal B)
const int PIN_BIN1 = 18; 
const int PIN_BIN2 = 19; 
const int PIN_PWMB = 21;

// Configuração Dinâmica dos Sensores
int NUM_SENSORES;
int PINOS_SENSORES[8];
int CENTRO_LINHA;

// Controle e Motores
const int FREQUENCIA_PWM = 20000;
const int CANAL_ESQ = 0; const int CANAL_DIR = 1;
const int RESOLUCAO = 8;
const int VELOCIDADE_MAXIMA = 200; 
int velocidade_base = 60;

int sensorMin[8]; int sensorMax[8]; int sensorValores[8];
int erro_anterior = 0; int integral = 0;

void setup() {
  // 1º PASSO: DESLIGA O BROWNOUT DETECTOR
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); 

  Serial.begin(115200);

  // 2º PASSO: CONFIGURA OS PINOS DA PONTE H, PWM E LED
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH); // Acorda a ponte H

  ledcSetup(CANAL_ESQ, FREQUENCIA_PWM, RESOLUCAO); ledcAttachPin(PIN_PWMA, CANAL_ESQ);
  ledcSetup(CANAL_DIR, FREQUENCIA_PWM, RESOLUCAO); ledcAttachPin(PIN_PWMB, CANAL_DIR);


  // TESTE RÁPIDO DE INICIALIZAÇÃO (POST)
  digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);   // Motor A: Frente
  digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, HIGH);  // Motor B: Frente (INVERTIDO)
  
  ledcWrite(CANAL_ESQ, 150); 
  ledcWrite(CANAL_DIR, 150);
  delay(200);
  // ========================================================

  pararMotores(); // Trava absoluta para estabilizar a rede Wi-Fi

  // 3º PASSO: LIGA O WI-FI COM SEGURANÇA
  if (MODO_TUNING) {
    NUM_SENSORES = 6;
    CENTRO_LINHA = 2500;
    int pinos_adc1[6] = {32, 33, 34, 35, 36, 39};
    for(int i=0; i<6; i++) PINOS_SENSORES[i] = pinos_adc1[i];
    iniciarWiFi(); 
  } else {
    NUM_SENSORES = 8;
    CENTRO_LINHA = 3500;
    int pinos_todos[8] = {25, 32, 33, 34, 35, 36, 39, 26};
    for(int i=0; i<8; i++) PINOS_SENSORES[i] = pinos_todos[i];
  }

  // 4º PASSO: CALIBRAÇÃO DOS SENSORES (Com LED de Status)
  calibrarSensores();
}

void loop() {
  if (MODO_TUNING) {
    server.handleClient();
  }

  int posicao = lerLinha(); 
  int erro_atual = posicao - CENTRO_LINHA; 
  
  int P = erro_atual;
  integral += erro_atual;
  int D = erro_atual - erro_anterior;

  int controle = (Kp * P) + (Ki * integral) + (Kd * D);
  erro_anterior = erro_atual;

  // CORRIGIDO: Sinais matemáticos corretos para fazer a curva na direção certa
  int vel_esq = velocidade_base + controle;
  int vel_dir = velocidade_base - controle;

  // LIMITADOR: Permite números negativos até -200 para engatar a ré
  vel_esq = constrain(vel_esq, -VELOCIDADE_MAXIMA, VELOCIDADE_MAXIMA);
  vel_dir = constrain(vel_dir, -VELOCIDADE_MAXIMA, VELOCIDADE_MAXIMA);

  // --- MOTOR ESQUERDO (Canal A) ---
  if (vel_esq >= 0) {
    // Velocidade positiva = Frente
    digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW); 
    ledcWrite(CANAL_ESQ, vel_esq);
  } else {
    // Velocidade negativa = Ré Ativa (inverte a ponte H)
    digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, HIGH); 
    ledcWrite(CANAL_ESQ, -vel_esq); 
  }

  // --- MOTOR DIREITO (Canal B - Logicamente Invertido fisicamente) ---
  if (vel_dir >= 0) {
    // Frente (Lembrando que o B está invertido por causa da montagem física)
    digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, HIGH); 
    ledcWrite(CANAL_DIR, vel_dir);
  } else {
    // Ré Ativa
    digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW); 
    ledcWrite(CANAL_DIR, -vel_dir); 
  }

  delay(2);
}

// ==========================================================
// FUNÇÕES DE REDE E WEB
// ==========================================================
void iniciarWiFi() {
  delay(1000); // Tempo para o Step-Down estabilizar ao ligar
  
  WiFi.setTxPower(WIFI_POWER_8_5dBm); // Reduz potência da antena para evitar quedas

  WiFi.softAP("Bala-De-Prata-Tuning", "12345678"); 
  Serial.println("Wi-Fi Iniciado! Conecte no celular e acesse: 192.168.4.1");

  server.on("/", []() {
    server.send(200, "text/html", PAGINA_HTML);
  });

  server.on("/setPID", []() {
    if(server.hasArg("p")) Kp = server.arg("p").toFloat();
    if(server.hasArg("i")) Ki = server.arg("i").toFloat();
    if(server.hasArg("d")) Kd = server.arg("d").toFloat();
    server.send(200, "text/plain", "OK");
  });

  server.on("/getErro", []() {
    server.send(200, "text/plain", String(erro_anterior));
  });

  server.begin();
}

// ==========================================================
// FUNÇÕES DE SENSOR E MOTOR 
// ==========================================================
void calibrarSensores() {
  // ACENDE O LED AZUL: A calibração começou! Esfregue o robô na linha agora.
  digitalWrite(PIN_LED, HIGH); 
  
  for (int i = 0; i < NUM_SENSORES; i++) { sensorMin[i] = 4095; sensorMax[i] = 0; }
  for (int i = 0; i < 500; i++) {
    for (int j = 0; j < NUM_SENSORES; j++) {
      int leitura = analogRead(PINOS_SENSORES[j]);
      if (leitura < sensorMin[j]) sensorMin[j] = leitura;
      if (leitura > sensorMax[j]) sensorMax[j] = leitura;
    }
    delay(10);
  }
  
  // APAGA O LED AZUL: Fim da calibração! Pare o robô centralizado na linha.
  digitalWrite(PIN_LED, LOW); 
  
  delay(3000); // Você tem 3 segundos de folga antes de os motores dispararem
}

int lerLinha() {
  long somaPonderada = 0; int somaTotal = 0; bool detectouLinha = false;
  for (int i = 0; i < NUM_SENSORES; i++) {
    int leituraRaw = analogRead(PINOS_SENSORES[i]);
    int valorNormalizado = map(leituraRaw, sensorMin[i], sensorMax[i], 0, 1000);
    valorNormalizado = constrain(valorNormalizado, 0, 1000);
    sensorValores[i] = valorNormalizado;
    if (valorNormalizado > 200) detectouLinha = true;
    somaPonderada += (long)valorNormalizado * (i * 1000);
    somaTotal += valorNormalizado;
  }
  
  // SISTEMA DE EMERGÊNCIA (O que evita o robô de se perder)
  if (!detectouLinha) {
    if (erro_anterior < 0) return 0;       
    else return (NUM_SENSORES - 1) * 1000; 
  }
  return somaPonderada / somaTotal;
}

void pararMotores() {
  ledcWrite(CANAL_ESQ, 0); ledcWrite(CANAL_DIR, 0);
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
}