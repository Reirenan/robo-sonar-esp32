#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <cerrno>
#include <lwip/sockets.h>

#include "wifi_config.h"
constexpr uint16_t PORTA_WIFI = 8765;
NetworkServer servidorWifi(PORTA_WIFI, 1);
NetworkClient clienteWifi;
bool wifiPronto = false;
unsigned long ultimoComandoWifi = 0;
Preferences preferencias;
Stream* cliente = nullptr;
unsigned long ultimoContato = 0;
const char* motivoFim = "";
float metaCm = 100.0f;
float kp = 6.0f, ki = 2.0f, kd = 0.6f;

// ESP32 clÃ¡ssico, Arduino-ESP32 3.x, ponte H e sensores FC-03.
constexpr uint8_t ENC_ESQ = 2, ENC_DIR = 15;
constexpr uint8_t PWM_ESQ = 13, PWM_DIR = 4;
constexpr uint8_t IN1_ESQ = 26, IN2_ESQ = 25;
constexpr uint8_t IN1_DIR = 33, IN2_DIR = 32;
constexpr uint32_t FREQUENCIA_PWM = 20000;
constexpr uint8_t BITS_PWM = 8;

constexpr int PWM_ESQ_BASE = 175;
constexpr int PWM_DIR_BASE = 180;
constexpr unsigned long AMOSTRA_MS = 200;
constexpr unsigned long AMOSTRA_VELOCIDADE_MS = 50;
constexpr unsigned long LIMITE_MALHA_FECHADA_MS = 120000;
constexpr unsigned long DURACAO_MALHA_ABERTA_MS = 6000;
constexpr unsigned long ACOMODACAO_MS = 300;

// Ganhos iniciais. A saÃ­da de cada controlador Ã© o tempo ligado em ms por amostra.
constexpr float MAX_TERMO_I = 20.0f;
constexpr float FATOR_DIRECAO_DIREITA = 0.53f;
constexpr float ZONA_MORTA_DIRECAO_PULSOS = 6.0f;
constexpr float GANHO_DIRECAO_MS_POR_PULSO = 0.8f;
constexpr float LIMITE_DIRECAO_MS = 40.0f;
constexpr float FRACAO_MAXIMA_DIRECAO = 0.25f;

enum Modo { MODO_P, MODO_I, MODO_D, MODO_PI, MODO_PD, MODO_PID, MODO_ABERTA, TOTAL_MODOS };
Modo modo = MODO_P;
const char* const NOMES[] = {"P", "I", "D", "PI", "PD", "PID", "ABERTA"};

portMUX_TYPE travaEncoders = portMUX_INITIALIZER_UNLOCKED;
bool pwmPronto = false;

// FC-03: uma borda de subida por furo, 20 pulsos por volta do disco.
// Os pulsos por volta da roda incluem a reduÃ§Ã£o quando o disco estÃ¡ no motor.
volatile unsigned long pulsosEsq = 0;
volatile unsigned long pulsosDir = 0;
// O encoder esquerdo atingiu a referência de 1 m após 1,51 m medidos no chão.
constexpr float PULSOS_METRO_ESQ_PADRAO = 901.0f / 1.51f;
constexpr float PULSOS_METRO_DIR_PADRAO = 1335.0f;
constexpr char CHAVE_ODOMETRIA[] = "cm_por_roda_v4";
float cmPorPulsoEsq = 100.0f / PULSOS_METRO_ESQ_PADRAO;
float cmPorPulsoDir = 100.0f / PULSOS_METRO_DIR_PADRAO;
bool rodando = false;
bool acomodando = false;
bool testeEncoders = false;
bool usarEncoderDireito = false;
bool testeCompleto = false;
unsigned long pulsosTesteEsq = 0;
unsigned long pulsosTesteDir = 0;
bool motorEsqLigado = false;
bool motorDirLigado = false;
int pwmBaseEsq = PWM_ESQ_BASE;
int pwmBaseDir = PWM_DIR_BASE;

unsigned long inicio = 0;
unsigned long ultimaAmostra = 0;
unsigned long ultimaMedicaoVelocidade = 0;
unsigned long tempoLigadoMs = 0;
unsigned long pulsosDirecaoEsq = 0;
unsigned long pulsosDirecaoDir = 0;
float erroDirecaoPulsos = 0.0f;
int ajusteDirecaoMs = 0;

struct ControleRoda {
  unsigned long pulsosAnteriores = 0;
  float velocidadeCmS = 0.0f;

  void medir(unsigned long pulsos, float cmPorPulso, float dt) {
    velocidadeCmS = (pulsos - pulsosAnteriores) * cmPorPulso / dt;
    pulsosAnteriores = pulsos;
  }

};

ControleRoda rodaEsq, rodaDir;
unsigned long fim = 0;
float erroAnterior = 0.0f;
float termoI = 0.0f;

void ARDUINO_ISR_ATTR contaEsq() {
  portENTER_CRITICAL_ISR(&travaEncoders);
  pulsosEsq = pulsosEsq + 1;
  portEXIT_CRITICAL_ISR(&travaEncoders);
}

void ARDUINO_ISR_ATTR contaDir() {
  portENTER_CRITICAL_ISR(&travaEncoders);
  pulsosDir = pulsosDir + 1;
  portEXIT_CRITICAL_ISR(&travaEncoders);
}

void zerarPulsos() {
  portENTER_CRITICAL(&travaEncoders);
  pulsosEsq = 0;
  pulsosDir = 0;
  portEXIT_CRITICAL(&travaEncoders);
}

void lerPulsos(unsigned long &esq, unsigned long &dir) {
  portENTER_CRITICAL(&travaEncoders);
  esq = pulsosEsq;
  dir = pulsosDir;
  portEXIT_CRITICAL(&travaEncoders);
}

void medirVelocidades(unsigned long agora) {
  const unsigned long intervalo = agora - ultimaMedicaoVelocidade;
  if (intervalo < AMOSTRA_VELOCIDADE_MS) return;

  unsigned long esq, dir;
  lerPulsos(esq, dir);
  const float dt = intervalo / 1000.0f;
  rodaEsq.medir(esq, cmPorPulsoEsq, dt);
  rodaDir.medir(dir, cmPorPulsoDir, dt);
  ultimaMedicaoVelocidade = agora;
}

float distanciaCm() {
  unsigned long esq, dir;
  lerPulsos(esq, dir);
  if (modo != MODO_ABERTA) {
    return usarEncoderDireito ? dir * cmPorPulsoDir : esq * cmPorPulsoEsq;
  }
  return (esq * cmPorPulsoEsq + dir * cmPorPulsoDir) / 2.0f;
}

void acionarMotores(bool ligarEsq, bool ligarDir) {
  ledcWrite(PWM_ESQ, ligarEsq ? pwmBaseEsq : 0);
  ledcWrite(PWM_DIR, ligarDir ? pwmBaseDir : 0);
  motorEsqLigado = ligarEsq;
  motorDirLigado = ligarDir;
}

struct QuadroWifi {
  size_t tamanho;
  size_t enviado;
  char linha[384];
};

constexpr uint8_t TOTAL_QUADROS = 8;
QuadroWifi filaWifi[TOTAL_QUADROS];
uint8_t primeiroQuadro = 0;
uint8_t quadrosPendentes = 0;

void transmitirWifi() {
  if (quadrosPendentes == 0) return;
  QuadroWifi &quadro = filaWifi[primeiroQuadro];
  const int bytes = send(clienteWifi.fd(), quadro.linha + quadro.enviado,
                         quadro.tamanho - quadro.enviado, MSG_DONTWAIT);
  if (bytes < 0) {
    if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) clienteWifi.stop();
    return;
  }
  quadro.enviado += bytes;
  if (quadro.enviado == quadro.tamanho) {
    primeiroQuadro = (primeiroQuadro + 1) % TOTAL_QUADROS;
    --quadrosPendentes;
  }
}

void enfileirarWifi(JsonDocument &doc, bool amostra) {
  if (clienteWifi.fd() < 0 || quadrosPendentes == TOTAL_QUADROS) return;
  // Deixa espaço para respostas mesmo com várias amostras pendentes.
  if (amostra && quadrosPendentes >= TOTAL_QUADROS / 2) return;
  const uint8_t indice = (primeiroQuadro + quadrosPendentes) % TOTAL_QUADROS;
  QuadroWifi &quadro = filaWifi[indice];
  const size_t tamanho = measureJson(doc);
  if (tamanho >= sizeof(quadro.linha)) return;
  serializeJson(doc, quadro.linha, sizeof(quadro.linha));
  quadro.linha[tamanho] = '\n';
  quadro.tamanho = tamanho + 1;
  quadro.enviado = 0;
  ++quadrosPendentes;
}

void mensagem(Stream &, const char* tipo, const char* detalhe) {
  JsonDocument doc;
  doc["tipo"] = tipo;
  doc["mensagem"] = detalhe;
  doc["calibrado"] = cmPorPulsoEsq > 0 && cmPorPulsoDir > 0;
  if (!strcmp(tipo, "STATUS")) {
    doc["pwm_pronto"] = pwmPronto;
    doc["teste_encoders_6s"] = true;
    unsigned long esquerda, direita;
    lerPulsos(esquerda, direita);
    doc["pulsos_esquerdo"] = esquerda;
    doc["pulsos_direito"] = direita;
    if (motivoFim[0] != '\0') doc["ultimo_fim"] = motivoFim;
  }
  if (!strcmp(tipo, "FIM") && testeEncoders) {
    doc["pulsos_teste_esquerdo"] = pulsosTesteEsq;
    doc["pulsos_teste_direito"] = pulsosTesteDir;
    doc["duracao_teste_ms"] = fim - inicio;
    doc["teste_completo"] = testeCompleto;
  }
  enfileirarWifi(doc, false);
}

void telemetria(Stream &, unsigned long agora) {
  JsonDocument doc;
  doc["tipo"] = "TELEMETRIA";
  doc["tempo_s"] = (agora - inicio) / 1000.0f;
  if (testeEncoders) {
    enfileirarWifi(doc, rodando);
    return;
  }
  const float posicao = distanciaCm();
  if (modo != MODO_ABERTA) doc["encoder_posicao"] = usarEncoderDireito ? "D" : "E";
  doc["referencia_m"] = metaCm / 100.0f;
  doc["posicao_m"] = posicao / 100.0f;
  doc["erro_m"] = (metaCm - posicao) / 100.0f;
  doc["pwm_esquerdo"] = motorEsqLigado ? pwmBaseEsq : 0;
  doc["pwm_direito"] = motorDirLigado ? pwmBaseDir : 0;
  if (modo == MODO_PID) {
    doc["erro_direcao_pulsos"] = erroDirecaoPulsos;
    doc["ajuste_direcao_ms"] = ajusteDirecaoMs;
  }
  doc["vel_esq_cm_s"] = rodaEsq.velocidadeCmS;
  doc["vel_dir_cm_s"] = rodaDir.velocidadeCmS;
  enfileirarWifi(doc, rodando);
}

void parar(unsigned long agora, const char* motivo) {
  tempoLigadoMs = 0;
  ajusteDirecaoMs = 0;
  acionarMotores(false, false);
  if (testeEncoders) lerPulsos(pulsosTesteEsq, pulsosTesteDir);
  rodando = false;
  acomodando = true;
  fim = agora;
  motivoFim = motivo;
}

void tratarComando(Stream &canal, const char* linha) {
  JsonDocument doc;
  if (deserializeJson(doc, linha)) {
    mensagem(canal, "ERRO", "Comando JSON invalido.");
    return;
  }
  const char* comando = doc["comando"] | "";
  if (comando[0] != '\0') ultimoComandoWifi = millis();
  if (!strcmp(comando, "STATUS")) {
    mensagem(canal, "STATUS", rodando || acomodando ? "Executando" : "Pronto");
    return;
  }
  if (!strcmp(comando, "PING")) {
    if (cliente == &canal) ultimoContato = millis();
    return;
  }
  if (!strcmp(comando, "PARAR")) {
    if (rodando) parar(millis(), "Parado pelo operador");
    else if (!acomodando) mensagem(canal, "STATUS", "Parado");
    return;
  }
  if (rodando || acomodando) {
    mensagem(canal, "ERRO", "Aguarde o fim do ensaio.");
    return;
  }
  if (!strcmp(comando, "REINICIAR")) {
    zerarPulsos();
    mensagem(canal, "STATUS", "Aguardando");
    return;
  }
  if (!strcmp(comando, "CONFIGURAR_ODOMETRIA")) {
    const float diametroMm = doc["diametro_mm"] | 0.0f;
    const float pulsosEsqPorVolta = doc["pulsos_esquerdo_por_volta"] | 0.0f;
    const float pulsosDirPorVolta = doc["pulsos_direito_por_volta"] | 0.0f;
    if (!(diametroMm >= 1 && diametroMm <= 1000) ||
        !(pulsosEsqPorVolta >= 1 && pulsosEsqPorVolta <= 100000) ||
        !(pulsosDirPorVolta >= 1 && pulsosDirPorVolta <= 100000)) {
      mensagem(canal, "ERRO", "Informe o diametro e os pulsos por volta de cada roda.");
      return;
    }
    const float circunferenciaCm = PI * diametroMm / 10.0f;
    const float fatores[] = {circunferenciaCm / pulsosEsqPorVolta,
                             circunferenciaCm / pulsosDirPorVolta};
    if (preferencias.putBytes(CHAVE_ODOMETRIA, fatores, sizeof(fatores)) != sizeof(fatores)) {
      mensagem(canal, "ERRO", "Falha ao salvar a odometria.");
      return;
    }
    cmPorPulsoEsq = fatores[0];
    cmPorPulsoDir = fatores[1];
    mensagem(canal, "STATUS", "Odometria configurada");
    return;
  }
  const bool ehTesteEncoders = !strcmp(comando, "TESTAR_ENCODERS");
  if (!ehTesteEncoders && strcmp(comando, "INICIAR")) {
    mensagem(canal, "ERRO", "Comando desconhecido.");
    return;
  }
  if (!pwmPronto || (!ehTesteEncoders && (cmPorPulsoEsq <= 0 || cmPorPulsoDir <= 0))) {
    mensagem(canal, "ERRO", "Confira o PWM e configure a odometria antes de iniciar.");
    return;
  }
  const char* nome = ehTesteEncoders ? "ABERTA" : (doc["controlador"] | "");
  const char* encoderPosicao = doc["encoder_posicao"] | "E";
  if (strcmp(encoderPosicao, "E") && strcmp(encoderPosicao, "D")) {
    mensagem(canal, "ERRO", "Escolha o encoder esquerdo ou direito para a posicao.");
    return;
  }
  int indice = 0;
  while (indice < TOTAL_MODOS && strcmp(nome, NOMES[indice])) ++indice;
  const float referencia = ehTesteEncoders ? 0.0f : (doc["referencia"] | -1.0f);
  const float ganhoP = ehTesteEncoders ? 0.0f : (doc["kp"] | -1.0f);
  const float ganhoI = ehTesteEncoders ? 0.0f : (doc["ki"] | -1.0f);
  const float ganhoD = ehTesteEncoders ? 0.0f : (doc["kd"] | -1.0f);
  const int baseEsq = doc["pwm_base_esquerdo"] | PWM_ESQ_BASE;
  const int baseDir = doc["pwm_base_direito"] | PWM_DIR_BASE;
  if (baseEsq < 0 || baseEsq > 255 || baseDir < 0 || baseDir > 255) {
    mensagem(canal, "ERRO", "PWM base invalido.");
    return;
  }
  if (ehTesteEncoders && (baseEsq == 0 || baseDir == 0)) {
    mensagem(canal, "ERRO", "O teste requer PWM positivo nos dois motores.");
    return;
  }
  if (indice == TOTAL_MODOS || !(referencia >= 0 && referencia <= 1) ||
      !(ganhoP >= 0 && ganhoP <= 20) || !(ganhoI >= 0 && ganhoI <= 20) ||
      !(ganhoD >= 0 && ganhoD <= 20)) {
    mensagem(canal, "ERRO", "Modo, referencia ou ganhos invalidos.");
    return;
  }
  testeEncoders = ehTesteEncoders;
  testeCompleto = false;
  modo = static_cast<Modo>(indice);
  usarEncoderDireito = !strcmp(encoderPosicao, "D");
  metaCm = 100.0f * referencia;
  kp = ganhoP;
  ki = ganhoI;
  kd = ganhoD;
  pwmBaseEsq = baseEsq;
  pwmBaseDir = baseDir;
  cliente = &canal;
  zerarPulsos();
  inicio = millis();
  ultimoContato = inicio;
  ultimaAmostra = inicio - AMOSTRA_MS;
  ultimaMedicaoVelocidade = inicio;
  tempoLigadoMs = 0;
  pulsosDirecaoEsq = 0;
  pulsosDirecaoDir = 0;
  erroDirecaoPulsos = 0.0f;
  ajusteDirecaoMs = 0;
  rodaEsq = ControleRoda{};
  rodaDir = ControleRoda{};
  erroAnterior = modo == MODO_D ? 0.0f : metaCm;
  termoI = 0.0f;
  rodando = true;
  mensagem(canal, "INICIADO", "Executando");
}

void receber(Stream &canal, char* linha, size_t &tamanho, bool &descartar) {
  for (unsigned int lidos = 0; lidos < 64 && canal.available(); ++lidos) {
    const int byte = canal.read();
    if (byte == '\n') {
      if (!descartar && tamanho > 0) {
        linha[tamanho] = '\0';
        tratarComando(canal, linha);
      }
      tamanho = 0;
      descartar = false;
    } else if (byte >= 0 && byte != '\r' && !descartar) {
      if (tamanho < 255) linha[tamanho++] = static_cast<char>(byte);
      else descartar = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PWM_ESQ, OUTPUT);
  pinMode(PWM_DIR, OUTPUT);
  digitalWrite(PWM_ESQ, LOW);
  digitalWrite(PWM_DIR, LOW);
  pinMode(IN1_ESQ, OUTPUT);
  pinMode(IN2_ESQ, OUTPUT);
  pinMode(IN1_DIR, OUTPUT);
  pinMode(IN2_DIR, OUTPUT);
  digitalWrite(IN1_ESQ, HIGH);
  digitalWrite(IN2_ESQ, LOW);
  digitalWrite(IN1_DIR, HIGH);
  digitalWrite(IN2_DIR, LOW);

  const bool pwmEsqPronto = ledcAttach(PWM_ESQ, FREQUENCIA_PWM, BITS_PWM);
  const bool pwmDirPronto = ledcAttach(PWM_DIR, FREQUENCIA_PWM, BITS_PWM);
  pwmPronto = pwmEsqPronto && pwmDirPronto;
  if (!pwmPronto) {
    Serial.println(F("Falha ao configurar o PWM. Motores desabilitados."));
    return;
  }
  acionarMotores(false, false);

  pinMode(ENC_ESQ, INPUT_PULLUP);
  pinMode(ENC_DIR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_ESQ), contaEsq, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_DIR), contaDir, RISING);
  preferencias.begin("odometria", false);
  // Usa os padrões da nova medição até que uma calibração seja salva nesta versão.
  float fatores[2];
  if (preferencias.isKey(CHAVE_ODOMETRIA) &&
      preferencias.getBytes(CHAVE_ODOMETRIA, fatores, sizeof(fatores)) == sizeof(fatores)) {
    cmPorPulsoEsq = fatores[0];
    cmPorPulsoDir = fatores[1];
  } else if (preferencias.getBytesLength("cm_por_roda_v3") == sizeof(fatores) &&
             preferencias.getBytes("cm_por_roda_v3", fatores, sizeof(fatores)) == sizeof(fatores)) {
    // A nova medição recalibra apenas a esquerda.
    cmPorPulsoDir = fatores[1];
  }
  Serial.println(F("Conectando ao ponto de acesso Renan..."));
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("robo-esp32");
  // O hotspot do celular escolhe a faixa IP. DHCP evita deixar o robô preso
  // a uma faixa antiga quando o hotspot é desligado, ligado ou troca de rede.
  WiFi.setAutoReconnect(true);
  WiFi.begin(REDE_WIFI, SENHA_WIFI);
}

bool conexaoWifiAberta() {
  const int socketWifi = clienteWifi.fd();
  if (socketWifi < 0) return false;
  char byte;
  const int resultado = recv(socketWifi, &byte, sizeof(byte), MSG_PEEK | MSG_DONTWAIT);
  return resultado > 0 ||
         (resultado < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR));
}

unsigned long calcularTempoLigado(float erro, unsigned long cicloMs) {
  const float dt = cicloMs / 1000.0f;
  const float proporcional = kp * erro;
  const float derivativo = kd * (erro - erroAnterior) / dt;
  if (modo == MODO_I || modo == MODO_PI || modo == MODO_PID) {
    float base = 0.0f;
    if (modo == MODO_PI) base = proporcional;
    if (modo == MODO_PID) base = proporcional + derivativo;
    // Limita o acÃºmulo Ã  margem disponÃ­vel no comando.
    const float teto = modo == MODO_I ? static_cast<float>(AMOSTRA_MS) : MAX_TERMO_I;
    const float margem = constrain(AMOSTRA_MS - base, 0.0f, teto);
    if (termoI < margem) termoI = min(termoI + ki * erro * dt, margem);
  }

  float saida = 0.0f;
  if (modo == MODO_P)   saida = proporcional;
  if (modo == MODO_I)   saida = termoI;
  if (modo == MODO_D)   saida = derivativo;
  if (modo == MODO_PI)  saida = proporcional + termoI;
  if (modo == MODO_PD)  saida = proporcional + derivativo;
  if (modo == MODO_PID) saida = proporcional + termoI + derivativo;

  erroAnterior = erro;
  return static_cast<unsigned long>(roundf(constrain(saida, 0.0f, static_cast<float>(AMOSTRA_MS))));
}

int calcularAjusteDirecao(unsigned long cicloMs) {
  unsigned long esq, dir;
  lerPulsos(esq, dir);
  const float deltaEsq = esq - pulsosDirecaoEsq;
  const float deltaDir = (dir - pulsosDirecaoDir) * FATOR_DIRECAO_DIREITA;
  pulsosDirecaoEsq = esq;
  pulsosDirecaoDir = dir;

  // Descarta saltos da correção de direção sem carregar o pico para o próximo ciclo.
  const float limitePulsos = 3.0f + 0.6f * cicloMs;
  if (deltaEsq > limitePulsos || deltaDir > limitePulsos) return 0;

  erroDirecaoPulsos += deltaEsq - deltaDir;
  const float excesso = fabsf(erroDirecaoPulsos) - ZONA_MORTA_DIRECAO_PULSOS;
  if (excesso <= 0.0f) return 0;
  const float limite = min(LIMITE_DIRECAO_MS, FRACAO_MAXIMA_DIRECAO * tempoLigadoMs);
  const int reducao = static_cast<int>(min(excesso * GANHO_DIRECAO_MS_POR_PULSO, limite));
  return erroDirecaoPulsos > 0.0f ? reducao : -reducao;
}

void loop() {
  static char linhaWifi[256];
  static size_t tamanhoWifi = 0;
  static bool descartarWifi = false;

  if (WiFi.status() != WL_CONNECTED) {
    if (wifiPronto) {
      if (rodando) parar(millis(), "Wi-Fi desconectado");
      clienteWifi.stop();
      cliente = nullptr;
      servidorWifi.end();
      MDNS.end();
      wifiPronto = false;
    }
    delay(10);
    return;
  }
  if (!wifiPronto) {
    servidorWifi.begin();
    if (MDNS.begin("robo-esp32")) MDNS.addService("robo", "tcp", PORTA_WIFI);
    Serial.print(F("Endereco do robo na rede do celular: "));
    Serial.println(WiFi.localIP());
    wifiPronto = true;
    primeiroQuadro = 0;
    quadrosPendentes = 0;
    tamanhoWifi = 0;
    descartarWifi = false;
  }

  if (!conexaoWifiAberta() || (!rodando && millis() - ultimoComandoWifi >= 7000)) {
    clienteWifi.stop();
    primeiroQuadro = 0;
    quadrosPendentes = 0;
    tamanhoWifi = 0;
    descartarWifi = false;
    if (rodando) parar(millis(), "Wi-Fi desconectado");
    clienteWifi = servidorWifi.accept();
    if (clienteWifi.fd() >= 0) {
      ultimoComandoWifi = millis();
      clienteWifi.setNoDelay(true);
    }
  }

  if (clienteWifi.fd() >= 0) receber(clienteWifi, linhaWifi, tamanhoWifi, descartarWifi);

  const unsigned long agora = millis();
  if (!testeEncoders && (rodando || acomodando)) medirVelocidades(agora);
  if (acomodando && agora - fim >= ACOMODACAO_MS) {
    acomodando = false;
    if (cliente != nullptr && conexaoWifiAberta()) {
      telemetria(*cliente, agora);
      mensagem(*cliente, "FIM", motivoFim);
    }
    cliente = nullptr;
  }
  transmitirWifi();
  if (!rodando) return;
  if (clienteWifi.fd() < 0 || agora - ultimoContato >= 2500) {
    parar(agora, clienteWifi.fd() >= 0 ? "Sem PING do supervisório" : "Wi-Fi desconectado");
    return;
  }
  const unsigned long cicloMs = agora - ultimaAmostra;
  const unsigned long decorrido = agora - inicio;
  if (modo == MODO_ABERTA) {
    if (decorrido >= DURACAO_MALHA_ABERTA_MS) {
      testeCompleto = testeEncoders;
      parar(agora, testeEncoders ? "Teste de encoders concluido" : "Tempo programado atingido");
      return;
    }
    if (!motorEsqLigado || !motorDirLigado) acionarMotores(true, true);
    if (cicloMs >= AMOSTRA_MS) {
      ultimaAmostra = agora;
      telemetria(*cliente, agora);
    }
    return;
  }

  if (decorrido >= LIMITE_MALHA_FECHADA_MS) {
    parar(agora, "Limite de tempo");
    return;
  }
  const float erro = metaCm - distanciaCm();
  if (erro <= 0.0f) {
    parar(agora, "Referencia atingida");
    return;
  }
  const bool atualizarPosicao = cicloMs >= AMOSTRA_MS;
  if (atualizarPosicao) {
    tempoLigadoMs = calcularTempoLigado(erro, cicloMs);
    if (modo == MODO_PID) ajusteDirecaoMs = calcularAjusteDirecao(cicloMs);
    ultimaAmostra = agora;
  }
  const unsigned long tempoNoCiclo = agora - ultimaAmostra;
  const bool ligarEsq = tempoNoCiclo < tempoLigadoMs - max(0, ajusteDirecaoMs);
  const bool ligarDir = tempoNoCiclo < tempoLigadoMs - max(0, -ajusteDirecaoMs);
  if (ligarEsq != motorEsqLigado || ligarDir != motorDirLigado) {
    acionarMotores(ligarEsq, ligarDir);
  }
  if (atualizarPosicao) telemetria(*cliente, agora);
}
