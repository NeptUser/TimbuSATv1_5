/***********************************************
*                 TIMBUSAT V2.2
* Potiguar Rocket Design | Diretoria de Ensino
*
* Firmware com SPIFlash + HTTP Server
* Armazena dados em CSV para leitura via app
*
* by: Pedro & Jessica
* Atualizado: 25/06/2025
***********************************************/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <SPIMemory.h>
#include <WiFi.h>
#include <WebServer.h>

// ===========================
// DEFINIÇÕES GERAIS
// ===========================

// ------ ESCOLHA O MODO WIFI ------
#define MODO_WIFI_AP        // comente esta linha para usar modo estação
// ----------------------------------

#define DEBUG 0
#define TCA_ADDR 0x70
#define BMP_ADDR 0x76

// Macro para debug - só imprime se DEBUG estiver habilitado
#if DEBUG
  #define DEBUG_PRINT(x) Serial.print(x)
  #define DEBUG_PRINTLN(x) Serial.println(x)
  #define DEBUG_PRINTF(f, ...) Serial.printf(f, ##__VA_ARGS__)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  #define DEBUG_PRINTF(f, ...)
#endif

#define NUM_BMP 4
#define NUM_MEDIDAS 5
#define TEMPO_VERIFICACAO_POUSO 30000
#define LED_PIN 2

// ===========================
// PARÂMETROS DE DETECÇÃO DE VOO
// ===========================
// Limiares de pressão para transições de estado (em Pa)
#define LIMIAR_DECOLAGEM 300      // Variação mínima para detectar decolagem (3 hPa)
#define LIMIAR_QUEDA 300          // Variação mínima para detectar início da queda (3 hPa)
#define LIMIAR_ESTABILIDADE 15   // Variação máxima para considerar estável (1.5 hPa)
#define LIMIAR_CONFIRMACAO 10    // Variação máxima para confirmação final (1 hPa)

// Contadores para validação de estados
#define MAX_VERIFICACOES_POUSO 5      // Verificações para FALLING -> LANDED
#define MAX_CONFIRMACOES_POUSO 5      // Confirmações para finalizar coleta

// Definições para FreeRTOS
#define STACK_SIZE 2048

// Declaração dos handles das tarefas
TaskHandle_t coletaDadosHandle;
TaskHandle_t verificaPousoHandle;
TaskHandle_t piscaLEDHandle;
TaskHandle_t serveHttpHandle;

// Semáforos para controle de acesso aos recursos
SemaphoreHandle_t sensorMutex;
SemaphoreHandle_t flashMutex;

// Protótipos das tarefas
void ColetaDadosTask(void *pvParameters);
void VerificaPousoTask(void *pvParameters);
void PiscaLEDTask(void *pvParameters);
void ServeHTTPTask(void *pvParameters);

SPIFlash flash(7);
Adafruit_BMP280 bmp[NUM_BMP];
bool bmp_ok[NUM_BMP];

float historicoPressao[NUM_BMP][NUM_MEDIDAS];
uint8_t indiceHistorico = 0;

float menorPressao = 999999.0;
float pressaoSolo = 0;
bool pressaoSoloInicializada = false;

// Variáveis para controle de microestados
float pressaoAnterior = 0;
uint8_t contadorVerificacaoPouso = 0;
uint8_t contadorConfirmacaoPouso = 0;

unsigned long ultimoCheckPouso = 0;
uint32_t memAddress = 0;
bool memState = false;

enum SystemState { IDLE, COLLECTING, STOPPED };
enum FlightState { FLIGHT_AWAIT, FLIGHT_ASCENT, FLIGHT_FALLING, FLIGHT_LANDED };

SystemState currentState = IDLE;
FlightState flightState = FLIGHT_AWAIT;

struct DataPack {
  uint32_t timeStamp;
  float pressure[NUM_BMP];
  SystemState state;
  FlightState flight;
};

DataPack ultimoDado;

// ===========================
// CONFIG WIFI
// ===========================
WebServer server(80);

#if !defined(MODO_WIFI_AP)
// -------- MODO ESTAÇÃO -------------
const char* ssid_sta = "MicroLabEmbarcados";
const char* pass_sta = "MicroElet81";
IPAddress local_IP(10, 13, 131, 124);
IPAddress gateway(10, 13, 131, 1);
IPAddress subnet(255, 255, 255, 0);
#else
// -------- MODO AP -------------
const char* ssid_ap = "TimbuSAT";
const char* pass_ap = "12345678";
IPAddress apIP(192, 168, 4, 1);
IPAddress apGateway(192, 168, 4, 1);
IPAddress apSubnet(255, 255, 255, 0);
#endif

void iniciarWiFi() {
#if defined(MODO_WIFI_AP)
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(apIP, apGateway, apSubnet);
  WiFi.softAP(ssid_ap, pass_ap);
  DEBUG_PRINTLN("WiFi em modo AP.");
  DEBUG_PRINT("IP: ");
  DEBUG_PRINTLN(WiFi.softAPIP());
#else
  WiFi.mode(WIFI_STA);
  if (!WiFi.config(local_IP, gateway, subnet)) {
    DEBUG_PRINTLN("Falha ao configurar IP estático!");
  }
  WiFi.begin(ssid_sta, pass_sta);
  DEBUG_PRINT("Conectando ao WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    DEBUG_PRINT(".");
  }
  DEBUG_PRINTLN("\nWiFi conectado.");
  DEBUG_PRINT("IP: ");
  DEBUG_PRINTLN(WiFi.localIP());
#endif
}

void desligarWiFi() {
#if defined(MODO_WIFI_AP)
  WiFi.softAPdisconnect(true);
#else
  WiFi.disconnect(true);
#endif
  WiFi.mode(WIFI_OFF);
  DEBUG_PRINTLN("WiFi desligado.");
}

// ===========================
// MUX I2C
// ===========================
void tcaSelect(uint8_t channel) {
  if (channel > 7) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

void tcaDisable() {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(0);
  Wire.endTransmission();
}

// ===========================
// Sensores e Memória SPI
// ===========================
void beginSensors() {
  for (uint8_t i = 0; i < NUM_BMP; i++) {
    tcaSelect(i);
    bmp_ok[i] = bmp[i].begin(BMP_ADDR);
    if (bmp_ok[i]) DEBUG_PRINTF("BMP %d iniciado.\n", i);
    else DEBUG_PRINTF("Falha no BMP %d.\n", i);
  }
  tcaDisable();
}

void beginMemory() {
  if (flash.begin()) {
    DEBUG_PRINTLN("Memória SPI OK.");
    memState = true;
  } else {
    DEBUG_PRINTLN("Falha na memória SPI.");
    while (1);
  }
}

void resetMemory() {
  // Apaga todos os dados da memória flash
  flash.eraseChip();
  
  // Reinicia o endereço de gravação
  memAddress = 0;
  
  DEBUG_PRINTLN("Memória apagada.");
}

void resetMemoryFull() {
  flash.eraseChip();
  memAddress = 0;
  currentState = IDLE;
  DEBUG_PRINTLN("Memória apagada.");
}

// ===========================
// Verificação de Estado de Voo
// ===========================
void verificarEstadoVoo() {
  // Calcula pressão média dos sensores funcionais
  float pressaoAtual = 0;
  uint8_t sensoresValidos = 0;
  
  for (uint8_t i = 0; i < NUM_BMP; i++) {
    if (bmp_ok[i] && ultimoDado.pressure[i] > 0) {
      pressaoAtual += ultimoDado.pressure[i];
      sensoresValidos++;
    }
  }
  
  if (sensoresValidos == 0) return; // Nenhum sensor válido
  
  pressaoAtual /= sensoresValidos;
  
  switch (flightState) {
    case FLIGHT_AWAIT:
      // Verifica se o foguete está subindo (pressão diminuindo)
      if (pressaoAnterior > 0 && pressaoAtual < (pressaoAnterior - LIMIAR_DECOLAGEM)) {
        flightState = FLIGHT_ASCENT;
        DEBUG_PRINTLN("Estado: AWAIT -> ASCENT");
      }
      break;
      
    case FLIGHT_ASCENT:
      // Atualiza menor pressão (maior altitude)
      if (pressaoAtual < menorPressao) {
        menorPressao = pressaoAtual;
      }
      
      // Verifica se começou a cair (pressão aumentando)
      if (pressaoAnterior > 0 && pressaoAtual > (pressaoAnterior + LIMIAR_QUEDA)) {
        flightState = FLIGHT_FALLING;
        DEBUG_PRINTLN("Estado: ASCENT -> FALLING");
      }
      break;
      
    case FLIGHT_FALLING:
      // Verifica se a queda parou (pressão estável)
      if (pressaoAnterior > 0 && abs(pressaoAtual - pressaoAnterior) < LIMIAR_ESTABILIDADE) {
        contadorVerificacaoPouso++;
        if (contadorVerificacaoPouso >= MAX_VERIFICACOES_POUSO) {
          flightState = FLIGHT_LANDED;
          contadorVerificacaoPouso = 0;
          contadorConfirmacaoPouso = 0;
          DEBUG_PRINTLN("Estado: FALLING -> LANDED");
        }
      } else {
        contadorVerificacaoPouso = 0; // Reset se houver variação
      }
      break;
      
    case FLIGHT_LANDED:
      // Confirma se a altitude está realmente constante
      if (pressaoAnterior > 0 && abs(pressaoAtual - pressaoAnterior) < LIMIAR_CONFIRMACAO) {
        contadorConfirmacaoPouso++;
        DEBUG_PRINTF("Confirmação pouso: %d/%d\n", contadorConfirmacaoPouso, MAX_CONFIRMACOES_POUSO * 2);
        
        // Primeira fase: 5 verificações + Segunda fase: mais 5 verificações
        if (contadorConfirmacaoPouso >= (MAX_CONFIRMACOES_POUSO * 2)) {
          DEBUG_PRINTLN("Pouso confirmado após dupla verificação!");
          // Estado permanece FLIGHT_LANDED e será detectado pela tarefa VerificaPouso
        }
      } else {
        // Se houver variação, volta para FALLING
        contadorConfirmacaoPouso = 0;
        flightState = FLIGHT_FALLING;
        DEBUG_PRINTLN("Estado: LANDED -> FALLING (falso positivo)");
      }
      break;
  }
  
  pressaoAnterior = pressaoAtual;
}

// ===========================
// Implementação das tarefas FreeRTOS
// ===========================

void ColetaDadosTask(void *pvParameters) {
  const TickType_t xFrequency = pdMS_TO_TICKS(10); // 10ms
  const TickType_t xFlightCheckFreq = pdMS_TO_TICKS(100); // 100ms para verificação de voo
  TickType_t xLastWakeTime = xTaskGetTickCount();
  TickType_t xLastFlightCheck = xTaskGetTickCount();
  
  for (;;) {
    // Espera pelo próximo ciclo
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
    
    if (currentState != COLLECTING) continue;
    
    // Adquire mutex para acesso aos sensores
    if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      ultimoDado = coletarDados();
      
      // Verifica estado de voo a cada 100ms
      if ((xTaskGetTickCount() - xLastFlightCheck) >= xFlightCheckFreq) {
        verificarEstadoVoo();
        xLastFlightCheck = xTaskGetTickCount();
      }
      
      xSemaphoreGive(sensorMutex);
      
      // Adquire mutex para acesso à memória flash
      if (xSemaphoreTake(flashMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        salvarDadoNaMemoria(ultimoDado);
        xSemaphoreGive(flashMutex);
      }
    }
  }
}

void VerificaPousoTask(void *pvParameters) {
  const TickType_t xFrequency = pdMS_TO_TICKS(TEMPO_VERIFICACAO_POUSO);
  TickType_t xLastWakeTime = xTaskGetTickCount();
  
  for (;;) {
    // Espera pelo próximo ciclo
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
    
    if (currentState != COLLECTING) continue;
    
    // Verifica se chegou ao estado LANDED e confirmou o pouso
    if (flightState == FLIGHT_LANDED && contadorConfirmacaoPouso >= (MAX_CONFIRMACOES_POUSO * 2)) {
      DEBUG_PRINTLN(">> Estado LANDED confirmado após dupla verificação. Encerrando coleta.");
      currentState = STOPPED;
      
      // Suspende as tarefas de coleta
      vTaskSuspend(coletaDadosHandle);
      vTaskSuspend(verificaPousoHandle);
      
      iniciarWiFi();
      vTaskResume(serveHttpHandle); // Retoma o servidor HTTP
    } else {
      DEBUG_PRINTF("Estado atual: %d, Confirmações: %d/%d\n", flightState, contadorConfirmacaoPouso, MAX_CONFIRMACOES_POUSO * 2);
    }
  }
}

void PiscaLEDTask(void *pvParameters) {
  static bool ledState = false;
  const TickType_t xFrequency = pdMS_TO_TICKS(500); // 500ms
  
  for (;;) {
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    vTaskDelay(xFrequency);
  }
}

void ServeHTTPTask(void *pvParameters) {
  for (;;) {
    if (WiFi.getMode() == WIFI_AP || WiFi.status() == WL_CONNECTED) {
      server.handleClient();
    }
    vTaskDelay(pdMS_TO_TICKS(10)); // 10ms
  }
}

// ===========================
// Coleta e Armazenamento
// ===========================
DataPack coletarDados() {
  DataPack dados;
  dados.timeStamp = millis();
  dados.state = currentState;
  dados.flight = flightState;

  for (uint8_t i = 0; i < NUM_BMP; i++) {
    if (!bmp_ok[i]) {
      dados.pressure[i] = -9999;
      continue;
    }

    tcaSelect(i);
    float p = bmp[i].readPressure();
    dados.pressure[i] = p;
    historicoPressao[i][indiceHistorico] = p;

    if (!pressaoSoloInicializada) {
      pressaoSolo = p;
      pressaoSoloInicializada = true;
    }

    if (p < menorPressao) menorPressao = p;
  }

  indiceHistorico = (indiceHistorico + 1) % NUM_MEDIDAS;
  tcaDisable();
  return dados;
}

void salvarDadoNaMemoria(DataPack dados) {
  if (flash.writeAnything(memAddress, dados)) {
    if (DEBUG) DEBUG_PRINTLN("Dado salvo.");
    memAddress += sizeof(DataPack);
  } else {
    DEBUG_PRINTLN("Erro ao salvar.");
  }
}

bool verificarPouso() {
  for (uint8_t s = 0; s < NUM_BMP; s++) {
    float min = historicoPressao[s][0];
    float max = historicoPressao[s][0];
    for (uint8_t i = 1; i < NUM_MEDIDAS; i++) {
      float v = historicoPressao[s][i];
      if (v < min) min = v;
      if (v > max) max = v;
    }
    if ((max - min) >= 500) return false;
  }
  return true;
}

// ===========================
// Handlers HTTP
// ===========================
void handleStatus() {
  DataPack dados = coletarDados();
  String resp = "";

  for (uint8_t i = 0; i < NUM_BMP; i++) {
    if (bmp_ok[i]) resp += String(dados.pressure[i] / 100.0);
    else resp += "-9999";
    if (i < NUM_BMP - 1) resp += ",";
  }

  resp += memState ? ",ok" : ",fail";

  int stateCode = 1;
  if (currentState == COLLECTING) stateCode = 2;
  else if (currentState == STOPPED) stateCode = 3;

  resp += "," + String(stateCode);
  server.send(200, "text/plain", resp);
}

void handleStart() {
  currentState = COLLECTING;
  flightState = FLIGHT_AWAIT;
  
  // Reset das variáveis de controle de microestados
  pressaoAnterior = 0;
  contadorVerificacaoPouso = 0;
  contadorConfirmacaoPouso = 0;
  
  vTaskResume(coletaDadosHandle);
  vTaskResume(verificaPousoHandle);
  server.send(200, "text/plain", "");
  delay(1000);
  desligarWiFi();
  vTaskSuspend(serveHttpHandle);
}

void handleDownload() {
  String dados = "Timestamp(ms),P1(hPa),P2(hPa),P3(hPa),P4(hPa),FlightState\n";
  uint32_t addr = 0;
  DataPack dado;

  while (flash.readAnything(addr, dado)) {
    dados += String(dado.timeStamp) + ",";
    for (uint8_t i = 0; i < NUM_BMP; i++) {
      dados += String(dado.pressure[i] / 100.0);
      if (i < NUM_BMP - 1) dados += ",";
    }
    dados += "," + String(dado.flight);
    dados += "\n";
    addr += sizeof(DataPack);
    if (addr >= memAddress) break;
  }
  server.send(200, "text/plain", dados);
}

void handleReset() {
  // Reset da memória SPI
  if (xSemaphoreTake(flashMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
    resetMemory();
    xSemaphoreGive(flashMutex);
  }
  
  // Reset das variáveis de estado do sistema
  currentState = IDLE;
  flightState = FLIGHT_AWAIT;
  
  // Reinicializa variáveis importantes
  menorPressao = 999999.0;
  indiceHistorico = 0;
  pressaoSoloInicializada = false;
  
  // Reset das variáveis de controle de microestados
  pressaoAnterior = 0;
  contadorVerificacaoPouso = 0;
  contadorConfirmacaoPouso = 0;
  
  // Reset do buffer histórico
  for (uint8_t s = 0; s < NUM_BMP; s++) {
    for (uint8_t i = 0; i < NUM_MEDIDAS; i++) {
      historicoPressao[s][i] = 0;
    }
  }
  
  // Suspende todas as tarefas relacionadas à coleta
  vTaskSuspend(coletaDadosHandle);
  vTaskSuspend(verificaPousoHandle);
  
  // Nova leitura da pressão do solo
  if (xSemaphoreTake(sensorMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
    tcaSelect(1);
    if (bmp_ok[1]) {
      pressaoSolo = bmp[1].readPressure();
      DEBUG_PRINTF("Nova pressão do solo: %.2f hPa\n", pressaoSolo/100.0);
      pressaoSoloInicializada = true;
    }
    tcaDisable();
    xSemaphoreGive(sensorMutex);
  }
  
  DEBUG_PRINTLN("Sistema reinicializado para novo uso.");
  server.send(200, "text/plain", "");
}

// ===========================
// Setup e Loop
// ===========================
void setup() {
  Serial.begin(115200);
  Wire.begin();
  DEBUG_PRINTLN("==== TIMBUSAT V2.2 ====");

  // Configurar LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Criar semáforos para acesso aos recursos compartilhados
  sensorMutex = xSemaphoreCreateMutex();
  flashMutex = xSemaphoreCreateMutex();

  // Inicialização de hardware
  beginSensors();
  tcaSelect(1);
  pressaoSolo = bmp[1].readPressure(); 
  beginMemory();
  iniciarWiFi();

  // Configuração do servidor HTTP
  server.on("/status", handleStatus);
  server.on("/coleta", handleStart);
  server.on("/dados", handleDownload);
  server.on("/reset", handleReset);
  server.begin();

  // Criar tarefas FreeRTOS
  xTaskCreate(
    ColetaDadosTask,      // Função da tarefa
    "ColetaDados",        // Nome da tarefa
    STACK_SIZE,           // Tamanho da pilha (words)
    NULL,                 // Parâmetro passado para a tarefa
    2,                    // Prioridade da tarefa
    &coletaDadosHandle    // Handle da tarefa
  );
  
  xTaskCreate(
    VerificaPousoTask,    // Função da tarefa
    "VerificaPouso",      // Nome da tarefa
    STACK_SIZE,           // Tamanho da pilha (words)
    NULL,                 // Parâmetro passado para a tarefa
    2,                    // Prioridade da tarefa
    &verificaPousoHandle  // Handle da tarefa
  );
  
  xTaskCreate(
    PiscaLEDTask,         // Função da tarefa
    "PiscaLED",           // Nome da tarefa
    STACK_SIZE / 2,       // Tamanho da pilha (words)
    NULL,                 // Parâmetro passado para a tarefa
    1,                    // Prioridade da tarefa (baixa)
    &piscaLEDHandle       // Handle da tarefa
  );
  
  xTaskCreate(
    ServeHTTPTask,        // Função da tarefa
    "ServeHTTP",          // Nome da tarefa
    STACK_SIZE * 2,       // Tamanho da pilha (words)
    NULL,                 // Parâmetro passado para a tarefa
    1,                    // Prioridade da tarefa
    &serveHttpHandle      // Handle da tarefa
  );
  
  // Inicialmente suspender as tarefas de coleta de dados
  vTaskSuspend(coletaDadosHandle);
  vTaskSuspend(verificaPousoHandle);
  
  // A tarefa ServeHTTP fica ativa para atender requisições HTTP
  // A tarefa PiscaLED fica ativa para piscar o LED
}

void loop() {
  // Loop principal fica vazio pois o FreeRTOS gerencia as tarefas
  vTaskDelay(pdMS_TO_TICKS(1000)); // Delay para evitar watchdog reset
}
