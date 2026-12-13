/*
  TCC - Técnico em Automação Industrial
  Sintonia empírica de controladores PID de velocidade de um robô móvel
  com tração diferencial. ESP32 + TB6612FNG + encoders + MPU6050.

  Revisão V2 - diagnóstico integrado do MPU6050.
  Bibliotecas: Wire e BluetoothSerial (Arduino-ESP32).
  MPU6050: leitura direta dos registradores I2C, sem MPU6050_tockn.
  Referência: InvenSense, RM-MPU-6000A-00, revisão 4.2.
  MPU: diagnóstico; GYRO: leitura única; GYRO=1/0: monitor parado.
  CALIBRAR: reinicializar sensor e calibrar offsets com motores desabilitados.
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
// Wire.begin() usa SDA=21 e SCL=22 na placa Generic ESP32.
// Conferir seleção de placa na IDE; os jumpers devem corresponder.

BluetoothSerial SerialBT;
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
Ganhos ganhosE = {5.0f, 1.0f, 0.05f};
Ganhos ganhosD = {10.0f, 1.0f, 0.05f};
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
// Estado de instrumentação: não confundir zero físico com falha I2C.
uint8_t enderecoMPU = 0;
bool barramentoOK = false, mpuOK = false, monitorGyro = false;
uint32_t errosMPU = 0, ultimoMPUus = 0, ultimoMonitorMs = 0;
const uint32_t PERIODO_MPU_US = 5000; // 200 Hz nominais, independente do PID
float ax = NAN, ay = NAN, az = NAN, gx = NAN, gy = NAN, gz = NAN, tempMPU = NAN;
float biasX = 0, biasY = 0, biasZ = 0, yawIntegrado = 0, gyroZAnterior = 0;
const char *erroMPU = "NAO_INICIALIZADO";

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
  bool mpuValido;
};
struct Amostra {
  uint32_t tempoMs, dtMs, pulsosE, pulsosD;
  float rpmE, rpmD;
  int pwmE, pwmD;
  float yaw, distE, distD, x, y;
  bool mpuOk;
  float gyroZ;
  uint32_t errosMpu;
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

// 10. MPU6050: diagnóstico, configuração e aquisição verificável.
// Cada leitura usa uma única transação de 14 bytes (aceleração, temperatura,
// giroscópio). Valida ACK, número de bytes e conteúdo impossível (aceleração
// toda zero em bancada). Não substitui uma calibração metrológica.
// Registradores: WHO_AM_I 0x75; PWR_MGMT_1 0x6B; dados 0x3B a 0x48.
// Escalas configuradas: ±2 g (16384 LSB/g), ±250 graus/s (131 LSB/(grau/s)).
// Integração trapezoidal do gyro Z compensado, com intervalo real em micros().
// Yaw é relativo, sujeito a deriva; eixo Z deve ser aproximadamente vertical.
struct LeituraMPU { float ax, ay, az, gx, gy, gz, temp; };
bool lerMPUBruto(LeituraMPU &l);
void guardarMPU(const LeituraMPU &l);

bool lerRegistradores(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t recebidos = Wire.requestFrom(addr, n, true);
  if (recebidos != n || (size_t)Wire.available() < n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < n; ++i) buf[i] = (uint8_t)Wire.read();
  return true;
}
bool escreverRegistrador(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(enderecoMPU);
  Wire.write(reg); Wire.write(valor);
  return Wire.endTransmission(true) == 0;
}
int16_t valor16(const uint8_t *b) {
  return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}
bool lerMPUBruto(LeituraMPU &l) {
  uint8_t b[14];
  if (!lerRegistradores(enderecoMPU, 0x3B, b, sizeof(b))) return false;
  int16_t aX = valor16(b), aY = valor16(b+2), aZ = valor16(b+4);
  if (aX == 0 && aY == 0 && aZ == 0) return false;
  l = {aX/16384.0f, aY/16384.0f, aZ/16384.0f,
       valor16(b+8)/131.0f, valor16(b+10)/131.0f, valor16(b+12)/131.0f,
       valor16(b+6)/340.0f + 36.53f};
  return true;
}
void falhaMPU(const char *motivo) {
  ++errosMPU;
  erroMPU = motivo;
  mpuOK = false; // falha fica retida até CALIBRAR; não integrar sobre lacunas
  ax = ay = az = gx = gy = gz = tempMPU = phiGraus = NAN;
  if (emMovimento) ensaio.mpuValido = false;
}
void guardarMPU(const LeituraMPU &l) {
  ax=l.ax; ay=l.ay; az=l.az; tempMPU=l.temp;
  gx=l.gx-biasX; gy=l.gy-biasY; gz=l.gz-biasZ;
}
bool inicializarMPU() {
  // Só executar com o robô parado. Bloqueia a partida até concluir calibração.
  pararMotores(); digitalWrite(STBY, LOW);
  mpuOK = false; monitorGyro = false; enderecoMPU = 0;
  if (!barramentoOK) { falhaMPU("BARRAMENTO_I2C"); return false; }
  uint8_t id = 0;
  for (uint8_t addr = 0x68; addr <= 0x69; ++addr) {
    if (lerRegistradores(addr, 0x75, &id, 1) && id == 0x68) {
      enderecoMPU = addr; break;
    }
  }
  if (!enderecoMPU) { falhaMPU("WHO_AM_I_SEM_RESPOSTA"); return false; }
  // Acordar sensor, configurar relógio, filtro interno e escalas.
  if (!escreverRegistrador(0x6B, 0x01) || !escreverRegistrador(0x6C, 0x00) ||
      !escreverRegistrador(0x1A, 0x03) || !escreverRegistrador(0x19, 0x04) ||
      !escreverRegistrador(0x1B, 0x00) || !escreverRegistrador(0x1C, 0x00)) {
    falhaMPU("CONFIGURACAO_I2C"); return false;
  }
  uint8_t cfg[4], pwr;
  if (!lerRegistradores(enderecoMPU, 0x19, cfg, 4) ||
      !lerRegistradores(enderecoMPU, 0x6B, &pwr, 1) ||
      cfg[0]!=4 || (cfg[1]&7)!=3 || (cfg[2]&0x18)!=0 || (cfg[3]&0x18)!=0 || (pwr&0x40)) {
    falhaMPU("CONFIGURACAO_NAO_CONFIRMADA"); return false;
  }
  mensagem("# MPU: endereço 0x%02X, WHO_AM_I=0x68. Mantenha imóvel para calibrar.", enderecoMPU);
  delay(800);
  const int N = 200;
  double sx=0, sy=0, sz=0;
  LeituraMPU l;
  for (int i=0; i<N; ++i) {
    if (!lerMPUBruto(l)) { falhaMPU("LEITURA_CALIBRACAO"); return false; }
    // Rejeita rotação evidente durante calibração; não garante imobilidade.
    if (fabsf(l.gx)>10 || fabsf(l.gy)>10 || fabsf(l.gz)>10) {
      falhaMPU("MOVIMENTO_NA_CALIBRACAO"); return false;
    }
    sx+=l.gx; sy+=l.gy; sz+=l.gz;
    delay(5);
  }
  biasX=sx/N; biasY=sy/N; biasZ=sz/N;
  guardarMPU(l);
  yawIntegrado=anguloReferenciaZ=phiGraus=yawMaxAbs=yawAnteriorAmostra=0;
  gyroZAnterior=gz; ultimoMPUus=micros();
  mpuOK=true; erroMPU="OK";
  mensagem("# MPU OK | offsets X=%.4f Y=%.4f Z=%.4f graus/s", biasX,biasY,biasZ);
  // STBY permanece LOW até uma partida explicitamente autorizada.
  return true;
}
void atualizarMPU(bool forcar = false);
void atualizarMPU(bool forcar) {
  if (!mpuOK) return;
  uint32_t agora = micros();
  if (!forcar && agora-ultimoMPUus < PERIODO_MPU_US) return;
  LeituraMPU l;
  if (!lerMPUBruto(l)) { falhaMPU("LEITURA_I2C_INCOMPLETA"); return; }
  agora = micros();
  uint32_t dt = agora-ultimoMPUus;
  ultimoMPUus=agora;
  guardarMPU(l);
  // Uma lacuna longa durante o ensaio torna a integral inválida. Parar e
  // preservar os dados. Em repouso, não extrapolar sobre transmissão de CSV.
  if (dt>100000 && emMovimento) { falhaMPU("LACUNA_TEMPORAL_MPU"); return; }
  if (dt<=100000) yawIntegrado += 0.5f*(gyroZAnterior+gz)*(dt/1000000.0f);
  gyroZAnterior=gz;
  phiGraus=yawIntegrado-anguloReferenciaZ;
  if (emMovimento) yawMaxAbs=fmaxf(yawMaxAbs,fabsf(phiGraus));
}
void imprimirMPU() {
  atualizarMPU(true);
  mensagem("# MPU | ok=%d | endereco=0x%02X | erros=%lu | estado=%s",
           (int)mpuOK,enderecoMPU,(unsigned long)errosMPU,erroMPU);
  if (!mpuOK) return;
  mensagem("# temp=%.2f C | acc X=%.4f Y=%.4f Z=%.4f g",tempMPU,ax,ay,az);
  mensagem("# gyro X=%.4f Y=%.4f Z=%.4f graus/s | yaw relativo=%.4f graus",gx,gy,gz,phiGraus);
  // Inclinações calculadas apenas com aceleração; não são ângulos fundidos.
  mensagem("# inclinacao acelerometro X=%.2f Y=%.2f graus",
           atan2f(ay,az)*180.0f/PI,atan2f(-ax,sqrtf(ay*ay+az*az))*180.0f/PI);
}
void zerarMedicoes() {
  atualizarMPU(true);
  anguloReferenciaZ = yawIntegrado;
  phiGraus = yawMaxAbs = yawAnteriorAmostra = mpuOK ? 0.0f : NAN;
  rpmEsq = rpmDir = 0;
  distanciaEsqM = distanciaDirM = 0;
  xM = yM = mpuOK ? 0.0f : NAN;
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
  if (mpuOK && ensaio.mpuValido) {
    xM += ds * cosf(yawMedioRad);
    yM += ds * sinf(yawMedioRad);
  } else xM = yM = NAN;
  yawAnteriorAmostra = phiGraus;
  Amostra &a = amostras[nAmostras++];
  a = {agora - inicioMs, dtMs, dpE, dpD, rpmEsq, rpmDir,
       pwmAplicadoE, pwmAplicadoD, phiGraus, distanciaEsqM, distanciaDirM, xM, yM,
       mpuOK, gz, errosMPU};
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
    if (!e.mpuValido) avaliacao = "MPU_INVALIDO";
    else if (strcmp(e.motivoFim, "TEMPO") || !nAmostras) avaliacao = "ENSAIO_INCOMPLETO";
    else avaliacao = e.yawMax <= TOLERANCIA_ANGULAR ? "DENTRO" : "FORA";
  }
  mensagem("# Maior |yaw| medido=%.3f graus; criterio +/-10 graus: %s | MPU valido=%d", e.yawMax, avaliacao,(int)e.mpuValido);
  if (csv) enviarLinha("ensaio;tempo_ms;dt_ms;modo;movimento;ref_esq_rpm;ref_dir_rpm;rpm_esq;rpm_dir;pwm_esq;pwm_dir;yaw_graus;dist_esq_m;dist_dir_m;x_m;y_m;pulsos_esq;pulsos_dir;kp_esq;ki_esq;kd_esq;kp_dir;ki_dir;kd_dir;pwm_base;pwm_minimo;duracao_planejada_ms;duracao_real_ms;fim;yaw_max_abs_graus;mpu_ok;gyro_z_dps;mpu_ensaio_ok;mpu_erros");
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
        "%lu;%lu;%lu;%s;%c;%s;%s;%.4f;%.4f;%d;%d;%.4f;%.6f;%.6f;%.6f;%.6f;%lu;%lu;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%d;%d;%lu;%lu;%s;%.4f;%d;%.4f;%d;%lu",
        (unsigned long)e.id, (unsigned long)a.tempoMs, (unsigned long)a.dtMs,
        nomeModo(e.modo), e.movimento, refE, refD, a.rpmE, a.rpmD, a.pwmE, a.pwmD,
        a.yaw, a.distE, a.distD, a.x, a.y, (unsigned long)a.pulsosE, (unsigned long)a.pulsosD,
        e.e.kp, e.e.ki, e.e.kd, e.d.kp, e.d.ki, e.d.kd, e.base, e.minimo,
        (unsigned long)e.duracaoPlanejadaMs, (unsigned long)e.duracaoRealMs, e.motivoFim, e.yawMax, (int)a.mpuOk, a.gyroZ, (int)e.mpuValido, (unsigned long)a.errosMpu);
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
  if (mpuOK) atualizarMPU(true);
  if (!mpuOK) {
    ensaio.mpuValido=false;
    if (!strcmp(motivo,"TEMPO")) motivo="FALHA_MPU";
    digitalWrite(STBY, LOW);
    xM=yM=NAN;
  }
  registrarAmostra(agora, pwmE, pwmD);
  emMovimento = false;
  ultimaParadaMs = agora;
  ensaio.duracaoRealMs = agora - inicioMs;
  ensaio.motivoFim = motivo;
  ensaio.yawMax = ensaio.mpuValido ? yawMaxAbs : NAN;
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
  atualizarMPU(true);
  if (!mpuOK) { mensagem("# ERRO: MPU inválido (%s). Use MPU e CALIBRAR.",erroMPU); return; }
  monitorGyro=false;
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
            ganhosEfetivos(ganhosE, modo), ganhosEfetivos(ganhosD, modo), "EM_CURSO", 0, true};
  nAmostras = 0;
  existeRegistro = false;
  zerarPID();
  zerarMedicoes();
  if (!mpuOK) { comandoAtual='P'; direcaoEsq=direcaoDir=0; mensagem("# ERRO: MPU falhou antes da partida."); return; }
  pwmEsqAtual = pwmDirAtual = base;
  // Janela e referência angular começam no instante de partida.
  inicioMs = ultimoControleMs = millis();
  emMovimento = true;
  digitalWrite(STBY, HIGH);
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
  mensagem("# V2: MPU ou GYRO consulta sensor | GYRO=1/0 monitor parado | CALIBRAR recalibra.");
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
  mensagem("# MPU ok=%d | estado=%s | erros=%lu",(int)mpuOK,erroMPU,(unsigned long)errosMPU);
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
  if (!strcmp(linha, "MPU") || !strcmp(linha, "GYRO")) { imprimirMPU(); return; }
  if (!strcmp(linha, "CALIBRAR")) {
    if (!inicializarMPU()) mensagem("# FALHA MPU: %s",erroMPU);
    else zerarMedicoes();
    // Não executar uma partida acumulada durante a calibração.
    while (SerialBT.available()) SerialBT.read();
    ultimaParadaMs=millis(); return;
  }
  if (!strcmp(linha, "GYRO=1") || !strcmp(linha, "GYRO=0")) {
    monitorGyro=linha[5]=='1'; ultimoMonitorMs=millis();
    mensagem("# Monitor MPU: %s (somente parado)",monitorGyro?"ATIVO":"DESATIVADO");
    return;
  }
  if (!strcmp(linha, "Z")) { zerarMedicoes(); mensagem("# Referência e odometria zeradas | MPU ok=%d",(int)mpuOK); return; }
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
  // Igual ao exemplo GetAllData: usa os pinos padrão da placa selecionada.
  barramentoOK=Wire.begin();
  if (barramentoOK) { Wire.setClock(100000); Wire.setTimeOut(10); }
  if (!inicializarMPU()) mensagem("# FALHA MPU: %s. Partida bloqueada.",erroMPU);
  zerarMedicoes();
  bluetoothOK = SerialBT.begin(NOME_BLUETOOTH);
  ultimaParadaMs = millis();
  mensagem("# Firmware V2 | Bluetooth: %s | %s", NOME_BLUETOOTH, bluetoothOK ? "PRONTO" : "FALHA");
  imprimirMPU();
  imprimirAjuda();
}
void loop() {
  bool conectado = bluetoothOK && SerialBT.hasClient();
  if (!conectado && emMovimento) finalizarEnsaio("DESCONEXAO");
  if (conectado != clienteAnterior) {
    tamanhoLinha = 0; descartarLinha = false;
    clienteAnterior = conectado;
    if (conectado) imprimirAjuda();
  }
  // Verifica o limite de tempo antes de ler dados ou executar novo controle.
  if (emMovimento && millis() - inicioMs >= ensaio.duracaoPlanejadaMs) finalizarEnsaio("TEMPO");
  atualizarMPU();
  if (emMovimento && !mpuOK) finalizarEnsaio("FALHA_MPU");
  if (emMovimento && millis() - inicioMs >= ensaio.duracaoPlanejadaMs) finalizarEnsaio("TEMPO");
  if (conectado) lerBluetooth();
  atualizarControle();
  if (!emMovimento && monitorGyro && millis()-ultimoMonitorMs>=1000) {
    ultimoMonitorMs=millis(); imprimirMPU();
  }
}
