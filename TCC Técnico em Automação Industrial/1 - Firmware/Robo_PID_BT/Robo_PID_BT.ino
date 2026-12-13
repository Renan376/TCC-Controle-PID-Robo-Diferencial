/*
  TCC - Técnico em Automação Industrial
  Sintonia empírica de controladores PID de velocidade de um robô móvel
  com tração diferencial. ESP32 + TB6612FNG + encoders + MPU6050.

  Bibliotecas: Wire, BluetoothSerial (Arduino-ESP32), MPU6050_tockn.
  Placa: ESP32 com Bluetooth Classic/SPP, como a utilizada no código original.

  COMUNICAÇÃO: enviar cada comando terminado em LF (\n), CR (\r) ou CRLF.
  F / T : movimento retilíneo (frente / trás), durante TEMPO.
  E / D : giro esquerdo / direito com PWM fixo (sentidos originais validados).
  P     : parar; S ou STATUS: consultar; Z: zerar referência e odometria exibida.
  MODO=ABERTA | P | PI | PID: escolher a estratégia para F/T.
  KPE, KIE, KDE, KPD, KID, KDD: ganhos independentes (ex.: KPE=15).
  V=8: referência angular em rad/s (módulo, 0 < V <= 8).
  TEMPO=2000: duração em ms (100 a 2000).
  PWMB=130 / PWMG=80 / PWMMIN=60: valores inteiros de PWM, 0 a 255.
  CSV=1: enviar dados em CSV após a parada (padrão); CSV=0: texto legível.
  LOG: retransmitir o CSV do último ensaio, inclusive após CSV=0.

  A comunicação e a gravação das amostras são separadas: durante o ensaio,
  os dados ficam em RAM; a transmissão do registro ocorre com motores parados.
  Cada ensaio começa com referência angular e odometria próprias, iguais a zero.
  O MPU6050 NÃO atua nos PIDs. A faixa ±10 graus é só critério de avaliação.
  Ensaios em área livre, velocidade reduzida e com supervisão de laboratório.
*/

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_tockn.h>
#include <BluetoothSerial.h>
#include <math.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdarg.h>
#include <string.h>

// 1. Pinagem: preservada do firmware original.
const int AIN1 = 13, AIN2 = 14, BIN1 = 12, BIN2 = 27;
const int PWMA = 26, PWMB = 25, STBY = 33;
const int ENCODER_ESQ = 19, ENCODER_DIR = 18;
const int SDA_MPU = 22, SCL_MPU = 21;

BluetoothSerial SerialBT;
MPU6050 mpu6050(Wire);
const char *NOME_BLUETOOTH = "Robo_PID_BT";
bool bluetoothOK = false;

// 2. Parâmetros físicos e experimentais.
// PPR nominal 20, divisor empírico 2: 40 pulsos equivalentes no cálculo.
// O fator já foi validado pelo autor; não equivale necessariamente ao PPR físico.
const float PPR = 20.0f;
const float DIVISOR_CALIBRACAO = 2.0f;
const float PPR_EQ = PPR * DIVISOR_CALIBRACAO;
const float RAIO_RODA_M = 0.045f;
const float COMPRIMENTO_RODA_M = 2.0f * PI * RAIO_RODA_M;
const float TOLERANCIA_ANGULAR = 10.0f;
const uint32_t INTERVALO_CONTROLE_MS = 100;
const uint32_t DURACAO_MAX_MS = 2000;
const uint32_t PAUSA_MIN_MS = 500; // intervalo mínimo entre acionamentos
uint32_t duracaoMovimentoMs = 2000;
int pwmBase = 130, pwmGiro = 80, pwmMinimoAtivo = 60;
float velocidadeAlvoRadS = 8.0f;
bool formatoCSV = true;

// 3. Ganhos e estados dos controladores. Ganhos iniciais do código anterior.
// Cada modo aplica somente as parcelas correspondentes, sem apagar os ganhos.
enum Modo { ABERTA, P_ONLY, PI_ONLY, PID_COMPLETO, GIRO_FIXO };
Modo modoSelecionado = PID_COMPLETO;
struct Ganhos { float kp, ki, kd; };
Ganhos ganhosE = {15.0f, 15.0f, 0.05f};
Ganhos ganhosD = {10.0f, 10.0f, 0.05f};
struct EstadoPID { float integral, erroAnterior; };
EstadoPID pidE = {0.0f, 0.0f}, pidD = {0.0f, 0.0f};

// 4. Contadores de pulsos. Região crítica compartilhada com as interrupções.
// Encoder de canal único: o sinal da velocidade é inferido do comando,
// não é medido diretamente. Rotação em sentido inesperado não é detectável.
portMUX_TYPE muxEncoder = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t pulsosEsqTotal = 0, pulsosDirTotal = 0;
uint32_t pulsosEsqAnterior = 0, pulsosDirAnterior = 0;
void IRAM_ATTR contarPulsoEsq() {
  portENTER_CRITICAL_ISR(&muxEncoder);
  ++pulsosEsqTotal;
  portEXIT_CRITICAL_ISR(&muxEncoder);
}
void IRAM_ATTR contarPulsoDir() {
  portENTER_CRITICAL_ISR(&muxEncoder);
  ++pulsosDirTotal;
  portEXIT_CRITICAL_ISR(&muxEncoder);
}
void lerContadores(uint32_t &e, uint32_t &d) {
  portENTER_CRITICAL(&muxEncoder);
  e = pulsosEsqTotal;
  d = pulsosDirTotal;
  portEXIT_CRITICAL(&muxEncoder);
}

// 5. Estado do movimento e odometria relativa ao início do ensaio.
bool emMovimento = false;
char comandoAtual = 'P';
int direcaoEsq = 0, direcaoDir = 0;
int pwmEsqAtual = 0, pwmDirAtual = 0;
uint32_t inicioMs = 0, ultimoControleMs = 0, ultimaParadaMs = 0;
float rpmEsq = 0, rpmDir = 0;
float distanciaEsqM = 0, distanciaDirM = 0, xM = 0, yM = 0;
float anguloReferenciaZ = 0, phiGraus = 0, yawMaxAbs = 0;
float yawAnteriorAmostra = 0;

// 6. Registro experimental. Metadados congelados ao iniciar o ensaio.
// Cada amostra representa o intervalo anterior: PWM aplicado nesse intervalo,
// pulsos medidos, RPM médio do intervalo e yaw no instante final.
struct Ensaio {
  uint32_t id, duracaoPlanejadaMs, duracaoRealMs;
  char movimento;
  Modo modo;
  float refRadS;
  int sinalE, sinalD, base, minimo;
  Ganhos e, d;
  const char *motivoFim;
  float yawMax;
};
struct Amostra {
  uint32_t tempoMs, dtMs, pulsosE, pulsosD;
  float rpmE, rpmD;
  int pwmE, pwmD;
  float yaw, distE, distD, x, y;
};
// 2 s / 100 ms = 20 intervalos; margem para amostra final parcial.
const size_t MAX_AMOSTRAS = 24;
Amostra amostras[MAX_AMOSTRAS];
size_t nAmostras = 0;
Ensaio ensaio = {};
uint32_t idEnsaio = 0;
bool existeRegistro = false;

// Buffer do protocolo textual. Linhas longas são descartadas integralmente.
char linhaBT[81];
size_t tamanhoLinha = 0;
bool descartarLinha = false;
bool clienteAnterior = false;

// 7. Funções de comunicação. Mensagens humanas iniciam com '#', permitindo
// que o Python ignore essas linhas (pandas.read_csv(..., comment='#')).
// Não chamá-las durante movimento normal: Bluetooth pode bloquear a escrita.
void enviarLinha(const char *linha) {
  Serial.println(linha);
  if (bluetoothOK && SerialBT.hasClient()) SerialBT.println(linha);
}
void mensagem(const char *fmt, ...) {
  char buf[384];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  enviarLinha(buf);
}
const char *nomeModo(Modo modo) {
  switch (modo) {
    case ABERTA: return "ABERTA";
    case P_ONLY: return "P";
    case PI_ONLY: return "PI";
    case PID_COMPLETO: return "PID";
    default: return "GIRO_FIXO";
  }
}
Ganhos ganhosEfetivos(Ganhos g, Modo modo) {
  if (modo == ABERTA || modo == GIRO_FIXO) return {0, 0, 0};
  if (modo == P_ONLY) { g.ki = 0; g.kd = 0; }
  if (modo == PI_ONLY) g.kd = 0;
  return g;
}

// 8. Acionamento do TB6612FNG: o sinal indica o sentido e o módulo o PWM.
// Mapeamento e polaridade preservados do código testado pelo autor.
void motorA(int velocidade) {
  velocidade = constrain(velocidade, -255, 255);
  digitalWrite(AIN1, velocidade > 0 ? HIGH : LOW);
  digitalWrite(AIN2, velocidade < 0 ? HIGH : LOW);
  analogWrite(PWMA, abs(velocidade));
}
void motorB(int velocidade) {
  velocidade = constrain(velocidade, -255, 255);
  digitalWrite(BIN1, velocidade > 0 ? HIGH : LOW);
  digitalWrite(BIN2, velocidade < 0 ? HIGH : LOW);
  analogWrite(PWMB, abs(velocidade));
}
void pararMotores() {
  motorA(0);
  motorB(0);
  pwmEsqAtual = pwmDirAtual = 0;
}
void aplicarPWMAtual() {
  if (!emMovimento) return;
  motorA(direcaoEsq * pwmEsqAtual);
  motorB(direcaoDir * pwmDirAtual);
}
void zerarPID() {
  pidE = {0, 0};
  pidD = {0, 0};
}

// 9. PID discreto na forma paralela, com PWM base (feedforward fixo).
// e = referência - velocidade medida (ambas em rad/s, em módulo).
// I = soma(e*dt); D = diferença de erros / dt.
// PWM = sat(PWM_base + Kp*e + Ki*I + Kd*D).
// A limitação de I em [-5,+5] e o PWM mínimo preservam o algoritmo original.
// Trata-se de um limitador integral simples, não de um anti-windup completo.
int atualizarPID(float alvo, float medido, float dt, Ganhos g, EstadoPID &estado) {
  if (dt <= 0.0f) return ensaio.base;
  float erro = alvo - medido;
  estado.integral = constrain(estado.integral + erro * dt, -5.0f, 5.0f);
  float derivada = (erro - estado.erroAnterior) / dt;
  estado.erroAnterior = erro;
  float pwm = ensaio.base + g.kp * erro + g.ki * estado.integral + g.kd * derivada;
  pwm = constrain(pwm, 0.0f, 255.0f);
  if (pwm > 0.0f && pwm < ensaio.minimo) pwm = ensaio.minimo;
  return (int)lroundf(pwm);
}

// 10. Aquisição do MPU6050. A biblioteca integra a velocidade do giroscópio.
// calcGyroOffsets() é executado no setup com o robô imóvel.
// O yaw é RELATIVO: não é orientação absoluta e está sujeito à deriva.
void atualizarMPU() {
  mpu6050.update();
  phiGraus = mpu6050.getAngleZ() - anguloReferenciaZ;
  if (emMovimento && isfinite(phiGraus)) yawMaxAbs = fmaxf(yawMaxAbs, fabsf(phiGraus));
}
void zerarMedicoes() {
  mpu6050.update();
  anguloReferenciaZ = mpu6050.getAngleZ();
  phiGraus = yawMaxAbs = yawAnteriorAmostra = 0;
  rpmEsq = rpmDir = 0;
  distanciaEsqM = distanciaDirM = xM = yM = 0;
  lerContadores(pulsosEsqAnterior, pulsosDirAnterior);
}

// 11. Salva uma amostra SEM fazer transmissão.
// RPM = 60 * Np / (PPR * divisor * dt).
// Distância de cada roda = Np / (PPR * divisor) * 2*pi*R, com sinal.
// X/Y são estimativas de odometria usando o yaw médio do intervalo.
// O MPU6050 não modifica o comando PWM nem a referência de velocidade.
void registrarAmostra(uint32_t agora, int pwmAplicadoE, int pwmAplicadoD) {
  uint32_t dtMs = agora - ultimoControleMs;
  if (!dtMs || nAmostras >= MAX_AMOSTRAS) return;
  float dt = dtMs / 1000.0f;
  uint32_t totalE, totalD;
  lerContadores(totalE, totalD);
  uint32_t dpE = totalE - pulsosEsqAnterior;
  uint32_t dpD = totalD - pulsosDirAnterior;
  pulsosEsqAnterior = totalE;
  pulsosDirAnterior = totalD;
  ultimoControleMs = agora;
  rpmEsq = (60.0f * dpE / (PPR_EQ * dt)) * direcaoEsq;
  rpmDir = (60.0f * dpD / (PPR_EQ * dt)) * direcaoDir;
  float dsE = (dpE / PPR_EQ) * COMPRIMENTO_RODA_M * direcaoEsq;
  float dsD = (dpD / PPR_EQ) * COMPRIMENTO_RODA_M * direcaoDir;
  distanciaEsqM += dsE;
  distanciaDirM += dsD;
  float ds = (dsE + dsD) / 2.0f;
  float yawMedioRad = ((yawAnteriorAmostra + phiGraus) / 2.0f) * PI / 180.0f;
  xM += ds * cosf(yawMedioRad);
  yM += ds * sinf(yawMedioRad);
  yawAnteriorAmostra = phiGraus;
  Amostra &a = amostras[nAmostras++];
  a = {agora - inicioMs, dtMs, dpE, dpD, rpmEsq, rpmDir,
       pwmAplicadoE, pwmAplicadoD, phiGraus, distanciaEsqM, distanciaDirM, xM, yM};
}

// 12. Exportação do último ensaio. CSV usa ';' e decimal com ponto.
// Campo ref_*_rpm vazio nos giros, pois nesses movimentos não existe setpoint.
// Nos ensaios ABERTA, ref_* é a referência NOMINAL para comparação, não usada
// no acionamento. As referências e RPM são assinadas; PWM contém magnitudes.
// O cabeçalho é repetido em cada bloco para permitir salvar ensaios separados.
void exportarRegistro(bool csv) {
  if (!existeRegistro) { mensagem("# Nenhum ensaio registrado."); return; }
  const Ensaio &e = ensaio;
  mensagem("# ENSAIO=%lu MODO=%s MOV=%c FIM=%s TEMPO_REAL_MS=%lu AMOSTRAS=%u",
           (unsigned long)e.id, nomeModo(e.modo), e.movimento, e.motivoFim,
           (unsigned long)e.duracaoRealMs, (unsigned)nAmostras);
  mensagem("# Ganhos efetivos E=%.4f/%.4f/%.4f D=%.4f/%.4f/%.4f; PWM base=%d minimo=%d",
           e.e.kp, e.e.ki, e.e.kd, e.d.kp, e.d.ki, e.d.kd, e.base, e.minimo);
  const char *avaliacao = "NAO_APLICAVEL";
  if (e.movimento == 'F' || e.movimento == 'T') {
    if (strcmp(e.motivoFim, "TEMPO") || !nAmostras) avaliacao = "ENSAIO_INCOMPLETO";
    else avaliacao = e.yawMax <= TOLERANCIA_ANGULAR ? "DENTRO" : "FORA";
  }
  mensagem("# Maior |yaw| medido=%.3f graus; criterio +/-10 graus: %s", e.yawMax, avaliacao);
  if (csv) enviarLinha("ensaio;tempo_ms;dt_ms;modo;movimento;ref_esq_rpm;ref_dir_rpm;rpm_esq;rpm_dir;pwm_esq;pwm_dir;yaw_graus;dist_esq_m;dist_dir_m;x_m;y_m;pulsos_esq;pulsos_dir;kp_esq;ki_esq;kd_esq;kp_dir;ki_dir;kd_dir;pwm_base;pwm_minimo;duracao_planejada_ms;duracao_real_ms;fim;yaw_max_abs_graus");
  char refE[24] = "", refD[24] = "";
  if (e.modo != GIRO_FIXO) {
    float refRPM = e.refRadS * 60.0f / (2.0f * PI);
    snprintf(refE, sizeof(refE), "%.4f", refRPM * e.sinalE);
    snprintf(refD, sizeof(refD), "%.4f", refRPM * e.sinalD);
  }
  for (size_t i = 0; i < nAmostras; ++i) {
    const Amostra &a = amostras[i];
    if (csv) {
      char buf[512];
      snprintf(buf, sizeof(buf),
        "%lu;%lu;%lu;%s;%c;%s;%s;%.4f;%.4f;%d;%d;%.4f;%.6f;%.6f;%.6f;%.6f;%lu;%lu;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%d;%d;%lu;%lu;%s;%.4f",
        (unsigned long)e.id, (unsigned long)a.tempoMs, (unsigned long)a.dtMs,
        nomeModo(e.modo), e.movimento, refE, refD, a.rpmE, a.rpmD, a.pwmE, a.pwmD,
        a.yaw, a.distE, a.distD, a.x, a.y, (unsigned long)a.pulsosE, (unsigned long)a.pulsosD,
        e.e.kp, e.e.ki, e.e.kd, e.d.kp, e.d.ki, e.d.kd, e.base, e.minimo,
        (unsigned long)e.duracaoPlanejadaMs, (unsigned long)e.duracaoRealMs, e.motivoFim, e.yawMax);
      enviarLinha(buf);
    } else {
      mensagem("# t=%lu ms | RPM E=%.2f D=%.2f | PWM E=%d D=%d | yaw=%.2f graus | X=%.3f Y=%.3f m",
        (unsigned long)a.tempoMs, a.rpmE, a.rpmD, a.pwmE, a.pwmD, a.yaw, a.x, a.y);
    }
  }
  mensagem("# FIM DO REGISTRO %lu", (unsigned long)e.id);
}

// 13. Finalização: corta o PWM ANTES de qualquer transmissão.
// O último intervalo parcial também é registrado. Não se contabiliza a
// distância após o corte do acionamento (inércia residual pode existir).
void finalizarEnsaio(const char *motivo) {
  if (!emMovimento) { pararMotores(); return; }
  uint32_t agora = millis();
  int pwmE = pwmEsqAtual, pwmD = pwmDirAtual;
  pararMotores();
  // Captura angular final logo após cortar o acionamento, sem novo PWM.
  atualizarMPU();
  if (!isfinite(phiGraus) && !strcmp(motivo, "TEMPO")) motivo = "FALHA_MPU";
  registrarAmostra(agora, pwmE, pwmD);
  emMovimento = false;
  ultimaParadaMs = agora;
  ensaio.duracaoRealMs = agora - inicioMs;
  ensaio.motivoFim = motivo;
  ensaio.yawMax = yawMaxAbs;
  direcaoEsq = direcaoDir = 0;
  comandoAtual = 'P';
  zerarPID();
  existeRegistro = true;
  // Descartar dados de comando que chegaram durante o ensaio, evitando
  // executar uma nova partida atrasada após a transmissão do registro.
  tamanhoLinha = 0;
  descartarLinha = false;
  for (int i = 0; i < 512 && SerialBT.available(); ++i) SerialBT.read();
  exportarRegistro(formatoCSV);
}

// 14. Início do ensaio. Não aceita nova partida enquanto outro ensaio ocorre.
// As associações E=(+1,-1) e D=(-1,+1) são EXATAMENTE as do código original.
void iniciarMovimento(char cmd) {
  if (emMovimento || !bluetoothOK || !SerialBT.hasClient()) return;
  if (millis() - ultimaParadaMs < PAUSA_MIN_MS) {
    mensagem("# Aguarde o robô estar completamente parado antes de novo ensaio.");
    return;
  }
  if (!isfinite(mpu6050.getAngleZ())) { mensagem("# ERRO: leitura angular inválida."); return; }
  bool reto = cmd == 'F' || cmd == 'T';
  comandoAtual = cmd;
  switch (cmd) {
    case 'F': direcaoEsq = +1; direcaoDir = +1; break;
    case 'T': direcaoEsq = -1; direcaoDir = -1; break;
    case 'E': direcaoEsq = +1; direcaoDir = -1; break;
    case 'D': direcaoEsq = -1; direcaoDir = +1; break;
    default: return;
  }
  Modo modo = reto ? modoSelecionado : GIRO_FIXO;
  int base = reto ? pwmBase : pwmGiro;
  ensaio = {++idEnsaio, duracaoMovimentoMs, 0, cmd, modo, velocidadeAlvoRadS,
            direcaoEsq, direcaoDir, base, pwmMinimoAtivo,
            ganhosEfetivos(ganhosE, modo), ganhosEfetivos(ganhosD, modo), "EM_CURSO", 0};
  nAmostras = 0;
  existeRegistro = false;
  zerarPID();
  zerarMedicoes();
  pwmEsqAtual = pwmDirAtual = base;
  // Janela e referência angular começam no instante de partida.
  inicioMs = ultimoControleMs = millis();
  emMovimento = true;
  aplicarPWMAtual();
}

// 15. Ciclo de controle: 100 ms nominal; usa dt REAL na fórmula e no PID.
void atualizarControle() {
  if (!emMovimento) return;
  uint32_t agora = millis();
  if (agora - inicioMs >= ensaio.duracaoPlanejadaMs) { finalizarEnsaio("TEMPO"); return; }
  uint32_t dtMs = agora - ultimoControleMs;
  if (dtMs < INTERVALO_CONTROLE_MS) return;
  if (nAmostras >= MAX_AMOSTRAS - 1) { finalizarEnsaio("LIMITE_LOG"); return; }
  registrarAmostra(agora, pwmEsqAtual, pwmDirAtual);
  if (ensaio.modo == ABERTA || ensaio.modo == GIRO_FIXO) return; // PWM realmente fixo
  float dt = dtMs / 1000.0f;
  const float RPM_PARA_RAD_S = 2.0f * PI / 60.0f;
  pwmEsqAtual = atualizarPID(ensaio.refRadS, fabsf(rpmEsq) * RPM_PARA_RAD_S, dt, ensaio.e, pidE);
  pwmDirAtual = atualizarPID(ensaio.refRadS, fabsf(rpmDir) * RPM_PARA_RAD_S, dt, ensaio.d, pidD);
  aplicarPWMAtual();
}

// 16. Protocolo Bluetooth e validação de valores.
void imprimirAjuda() {
  mensagem("# Comandos: F frente | T trás | E esquerda | D direita | P parar");
  mensagem("# S/STATUS parâmetros | Z zerar referência | LOG exportar último CSV");
  mensagem("# MODO=ABERTA/P/PI/PID | V=8 | TEMPO=2000 | CSV=1 ou CSV=0");
  mensagem("# KPE=15 KIE=15 KDE=0.05 | KPD=10 KID=10 KDD=0.05 (um por linha)");
  mensagem("# PWMB=130 PWMG=80 PWMMIN=60 | cada comando termina em CR, LF ou CRLF.");
}
void imprimirStatus() {
  Ganhos e = ganhosEfetivos(ganhosE, modoSelecionado);
  Ganhos d = ganhosEfetivos(ganhosD, modoSelecionado);
  mensagem("# STATUS | MODO=%s | V=%.3f rad/s (%.3f RPM) | TEMPO=%lu ms | CSV=%d",
      nomeModo(modoSelecionado), velocidadeAlvoRadS, velocidadeAlvoRadS * 60.0f / (2.0f * PI),
      (unsigned long)duracaoMovimentoMs, (int)formatoCSV);
  mensagem("# Ganhos configurados E=%.4f/%.4f/%.4f D=%.4f/%.4f/%.4f", ganhosE.kp, ganhosE.ki, ganhosE.kd, ganhosD.kp, ganhosD.ki, ganhosD.kd);
  mensagem("# Ganhos efetivos E=%.4f/%.4f/%.4f D=%.4f/%.4f/%.4f", e.kp, e.ki, e.kd, d.kp, d.ki, d.kd);
  mensagem("# PWM base=%d giro=%d mínimo=%d | R=45 mm | PPR=20 | divisor=2 | Ts nominal=100 ms", pwmBase, pwmGiro, pwmMinimoAtivo);
  mensagem("# Última amostra RPM E=%.2f D=%.2f | dist E=%.4f D=%.4f m | X=%.4f Y=%.4f m | yaw atual=%.3f graus", rpmEsq, rpmDir, distanciaEsqM, distanciaDirM, xM, yM, phiGraus);
}
char *aparar(char *s) {
  while (isspace((unsigned char)*s)) ++s;
  size_t n = strlen(s);
  while (n && isspace((unsigned char)s[n-1])) s[--n] = '\0';
  return s;
}
bool lerNumero(const char *s, float &valor) {
  char *fim;
  valor = strtof(s, &fim);
  return fim != s && *fim == '\0' && isfinite(valor);
}
bool inteiroNaFaixa(float v, int minimo, int maximo) {
  return v >= minimo && v <= maximo && floorf(v) == v;
}
void processarLinha(char *entrada) {
  char *linha = aparar(entrada);
  for (char *p = linha; *p; ++p) *p = (char)toupper((unsigned char)*p);
  if (!*linha) return;
  // Durante a execução, só P é aceito. Demais comandos não modificam o ensaio
  // nem geram transmissão que possa atrasar o ciclo de controle.
  if (emMovimento) { if (!strcmp(linha, "P")) finalizarEnsaio("PARADA_MANUAL"); return; }
  if (!strcmp(linha, "P")) { pararMotores(); mensagem("# Robô parado."); return; }
  if (!strcmp(linha, "S") || !strcmp(linha, "STATUS")) { imprimirStatus(); return; }
  if (!strcmp(linha, "HELP") || !strcmp(linha, "AJUDA")) { imprimirAjuda(); return; }
  if (!strcmp(linha, "LOG")) { exportarRegistro(true); return; }
  if (!strcmp(linha, "Z")) { zerarMedicoes(); mensagem("# Referência angular e odometria exibida zeradas."); return; }
  if (strlen(linha) == 1 && strchr("FTED", linha[0])) { iniciarMovimento(linha[0]); return; }
  char *igual = strchr(linha, '=');
  if (!igual) { mensagem("# ERRO: comando inválido. Use AJUDA."); return; }
  *igual = '\0';
  char *chave = aparar(linha), *valorTexto = aparar(igual + 1);
  if (!strcmp(chave, "MODO")) {
    if (!strcmp(valorTexto, "ABERTA")) modoSelecionado = ABERTA;
    else if (!strcmp(valorTexto, "P")) modoSelecionado = P_ONLY;
    else if (!strcmp(valorTexto, "PI")) modoSelecionado = PI_ONLY;
    else if (!strcmp(valorTexto, "PID")) modoSelecionado = PID_COMPLETO;
    else { mensagem("# ERRO: MODO deve ser ABERTA, P, PI ou PID."); return; }
    mensagem("# AJUSTE MODO=%s", nomeModo(modoSelecionado)); return;
  }
  float v;
  if (!lerNumero(valorTexto, v)) { mensagem("# ERRO: valor numérico inválido (use ponto decimal)."); return; }
  float *ganho = nullptr;
  if (!strcmp(chave,"KPE")) ganho = &ganhosE.kp;
  else if (!strcmp(chave,"KIE")) ganho = &ganhosE.ki;
  else if (!strcmp(chave,"KDE")) ganho = &ganhosE.kd;
  else if (!strcmp(chave,"KPD")) ganho = &ganhosD.kp;
  else if (!strcmp(chave,"KID")) ganho = &ganhosD.ki;
  else if (!strcmp(chave,"KDD")) ganho = &ganhosD.kd;
  if (ganho) {
    // Limite de entrada do firmware, não uma faixa de sintonia recomendada.
    if (v < 0 || v > 1000) { mensagem("# ERRO: ganho fora do intervalo 0 a 1000."); return; }
    *ganho = v;
  } else if (!strcmp(chave,"V") && v > 0 && v <= 8) velocidadeAlvoRadS = v;
  else if (!strcmp(chave,"TEMPO") && inteiroNaFaixa(v, 100, DURACAO_MAX_MS)) duracaoMovimentoMs = (uint32_t)v;
  else if (!strcmp(chave,"PWMB") && inteiroNaFaixa(v, 0, 255)) pwmBase = (int)v;
  else if (!strcmp(chave,"PWMG") && inteiroNaFaixa(v, 0, 255)) pwmGiro = (int)v;
  else if (!strcmp(chave,"PWMMIN") && inteiroNaFaixa(v, 0, 255)) pwmMinimoAtivo = (int)v;
  else if (!strcmp(chave,"CSV") && inteiroNaFaixa(v, 0, 1)) formatoCSV = (v == 1);
  else { mensagem("# ERRO: parâmetro desconhecido ou fora dos limites. Use AJUDA."); return; }
  mensagem("# AJUSTE %s=%.4f", chave, v);
}
void lerBluetooth() {
  // Limita bytes por iteração para que uma rajada de dados não monopolize o loop.
  for (int i = 0; i < 64 && SerialBT.available(); ++i) {
    char c = (char)SerialBT.read();
    if (c == '\r' || c == '\n') {
      if (!descartarLinha && tamanhoLinha) {
        linhaBT[tamanhoLinha] = '\0';
        processarLinha(linhaBT);
      }
      tamanhoLinha = 0;
      descartarLinha = false;
      // Não iniciar outra ação a partir de vários comandos acumulados na mesma
      // iteração durante a finalização. O loop reavalia o tempo e a conexão.
      break;
    } else if (!descartarLinha) {
      if (tamanhoLinha < sizeof(linhaBT) - 1 && c != '\0') linhaBT[tamanhoLinha++] = c;
      else descartarLinha = true;
    }
  }
}

// 17. Inicialização e laço principal.
void setup() {
  // Inicializar saídas antes de comunicação/calibração para impedir partida.
  pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(PWMA, OUTPUT); pinMode(PWMB, OUTPUT);
  pararMotores();
  Serial.begin(115200);
  pinMode(ENCODER_ESQ, INPUT_PULLUP); pinMode(ENCODER_DIR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_ESQ), contarPulsoEsq, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_DIR), contarPulsoDir, RISING);
  Wire.begin(SDA_MPU, SCL_MPU);
  mpu6050.begin();
  Serial.println("# MPU6050: mantenha a plataforma imóvel durante a calibração.");
  mpu6050.calcGyroOffsets(true);
  zerarMedicoes();
  bluetoothOK = SerialBT.begin(NOME_BLUETOOTH);
  if (bluetoothOK) digitalWrite(STBY, HIGH);
  ultimaParadaMs = millis();
  mensagem("# Bluetooth: %s | %s", NOME_BLUETOOTH, bluetoothOK ? "PRONTO" : "FALHA");
  imprimirAjuda();
}
void loop() {
  if (!bluetoothOK) return;
  bool conectado = SerialBT.hasClient();
  if (!conectado && emMovimento) finalizarEnsaio("DESCONEXAO");
  if (conectado != clienteAnterior) {
    tamanhoLinha = 0; descartarLinha = false;
    clienteAnterior = conectado;
    if (conectado) imprimirAjuda();
  }
  // Verifica o limite de tempo antes de ler dados ou executar novo controle.
  if (emMovimento && millis() - inicioMs >= ensaio.duracaoPlanejadaMs) finalizarEnsaio("TEMPO");
  atualizarMPU();
  if (emMovimento && !isfinite(phiGraus)) finalizarEnsaio("FALHA_MPU");
  if (emMovimento && millis() - inicioMs >= ensaio.duracaoPlanejadaMs) finalizarEnsaio("TEMPO");
  if (conectado) lerBluetooth();
  atualizarControle();
}
