/*
  Monitor ECG con DOS pantallas - LBINS Grupo 5
  Arduino UNO + AD8232 + LED RGB + LED de latido + zumbador pasivo + 2 OLED 128x64

  LED verde : ritmo estable (60-100 BPM)  -> pitido corto (1500 Hz) con cada latido
  LED azul  : bradicardia (< 60 BPM)      -> tono continuo de 2000 Hz
  LED rojo  : taquicardia (> 100 BPM)     -> tono continuo de 3000 Hz
  SIN PICOS, SIN SENAL y MIDIENDO          -> sin sonido
  LED pulso : parpadea con cada latido, como en un monitor de hospital
  Boton     : MUTE en NORMAL, BRADI y TAQUI. Primera pulsacion silencia, segunda reactiva. Un cambio de estado cancela el MUTE.

  PANTALLA 1 (I2C hardware: SDA -> A4, SCL -> A5, direccion 0x3C)
    Arriba : BPM en letra grande
    Abajo : onda del ECG

  PANTALLA 2 (I2C por software: SDA -> D4, SCL -> D3, direccion 0x3C)
    Arriba : estado en letra grande (RITMO ESTABLE / BRADICARDIA /TAQUICARDIA), en negativo cuando hay alarma
    Abajo : ALARMA ACTIVA, SILENCIADA o SIN ALARMA
*/

#include <Wire.h>
#include <U8x8lib.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "V5 requiere Arduino UNO clasico con ATmega328P a 16 MHz"
#endif

// Pines
const int PIN_INTERRUPTOR_SERIE = 2;  // interruptor entre D2 y GND
const int PIN_ECG        = A0;  // OUTPUT del AD8232
const int PIN_LO_MAS     = 10;  // LO+ del AD8232
const int PIN_LO_MENOS   = 11;  // LO- del AD8232
const int PIN_LED_VERDE  = 5;   // estable
const int PIN_LED_AZUL   = 6;   // bradicardia
const int PIN_LED_ROJO   = 7;   // taquicardia
const int PIN_BUZZER     = 8;   // pin S del modulo zumbador
const int PIN_BOTON      = 12;  // boton de silencio: NO -> D12, C -> GND
const int PIN_LED_PULSO  = 13;  // LED que parpadea con cada latido (+ LED de la placa)

// Pantalla 1 (I2C hardware): SDA -> A4, SCL -> A5
// Pantalla 2 (I2C por software): SDA -> D4, SCL ->D3
const int PIN_P2_SDA     = 4;   // SDA de la pantalla 2
const int PIN_P2_SCL     = 3;   // SCL de la pantalla 2

// Pantallas
const uint8_t DIR_PANTALLA_1 = 0x3C;
const uint8_t DIR_PANTALLA_2 = 0x3C;  // Aunque tenga la misma dirección va en otro bus
const unsigned long I2C_HZ = 400000;

// Pantalla 1: onda y BPM
U8X8_SSD1306_128X64_NONAME_HW_I2C pantalla(U8X8_PIN_NONE);
// Bus I2C por software RAPIDO para la pantalla 2.
// Aqui se mueven los pines directamente con los registros del microcontrolador
volatile uint8_t *ddrSdaP2, *portSdaP2, *pinSdaP2, *ddrSclP2, *portSclP2;
uint8_t mascaraSdaP2, mascaraSclP2;

// Linea suelta = entrada con pull-up (la resistencia la sube a 1).
// Linea a 0  = salida a nivel bajo. Nunca se fuerza un 1.
static inline void sdaUno()  { *ddrSdaP2 &= ~mascaraSdaP2; *portSdaP2 |= mascaraSdaP2; }
static inline void sdaCero() { *portSdaP2 &= ~mascaraSdaP2; *ddrSdaP2 |= mascaraSdaP2; }
static inline void sclUno()  { *ddrSclP2 &= ~mascaraSclP2; *portSclP2 |= mascaraSclP2; }
static inline void sclCero() { *portSclP2 &= ~mascaraSclP2; *ddrSclP2 |= mascaraSclP2; }
static inline void esperaI2C() { delayMicroseconds(2); }

static void enviarByteP2(uint8_t b) {
  for (uint8_t m = 0x80; m; m >>= 1) {
    if (b & m) sdaUno(); else sdaCero();
    esperaI2C();
    sclUno(); esperaI2C();
    sclCero();
  }
  sdaUno(); esperaI2C();          // noveno pulso: la pantalla contesta (ACK)
  sclUno(); esperaI2C();
  sclCero();
}

extern "C" uint8_t byteRapidoP2(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
  uint8_t *datos = (uint8_t *)arg_ptr;
  switch (msg) {
    case U8X8_MSG_BYTE_INIT:
      ddrSdaP2 = portModeRegister(digitalPinToPort(PIN_P2_SDA));
      portSdaP2 = portOutputRegister(digitalPinToPort(PIN_P2_SDA));
      mascaraSdaP2 = digitalPinToBitMask(PIN_P2_SDA);
      ddrSclP2 = portModeRegister(digitalPinToPort(PIN_P2_SCL));
      portSclP2 = portOutputRegister(digitalPinToPort(PIN_P2_SCL));
      mascaraSclP2 = digitalPinToBitMask(PIN_P2_SCL);
      sdaUno(); sclUno(); esperaI2C();
      break;
    case U8X8_MSG_BYTE_SET_DC:
      break;
    case U8X8_MSG_BYTE_START_TRANSFER:  // condicion START + direccion
      sdaUno(); sclUno(); esperaI2C();
      sdaCero(); esperaI2C();
      sclCero();
      enviarByteP2(u8x8_GetI2CAddress(u8x8));
      break;
    case U8X8_MSG_BYTE_SEND:
      while (arg_int--) enviarByteP2(*datos++);
      break;
    case U8X8_MSG_BYTE_END_TRANSFER:    // condicion STOP
      sdaCero(); esperaI2C();
      sclUno(); esperaI2C();
      sdaUno(); esperaI2C();
      break;
    default:
      return 0;
  }
  return 1;
}

// Pantalla SSD1306 128x64 con el bus rapido
class PantallaI2CSoftRapida : public U8X8 {
 public:
  PantallaI2CSoftRapida() : U8X8() {
    u8x8_Setup(getU8x8(), u8x8_d_ssd1306_128x64_noname, u8x8_cad_ssd13xx_fast_i2c,
               byteRapidoP2, u8x8_gpio_and_delay_arduino);
  }
};

// Pantalla 2: estado del ritmo, en su propio bus I2C por software rapido
PantallaI2CSoftRapida pantalla2;

// Estado de presentacion: el que ven las pantallas, el LED RGB y el sonido
enum Estado { SUELTOS, MIDIENDO, NORMAL, BRADI, TAQUI, SIN_PICOS };
// Estado interno: calidad/disponibilidad de la adquisicion frente al ritmo.
enum EstadoAdquisicion { ADQ_SUELTOS, ADQ_MIDIENDO, ADQ_VALIDA, ADQ_SIN_PICOS };
enum EstadoRitmo { RITMO_INDETERMINADO, RITMO_NORMAL, RITMO_BRADI, RITMO_TAQUI };
struct ResultadoECG {
  float ecg;
  float umbral;
  bool latidoNuevo;
  bool conectados;
};

// ---------------- Umbrales clinicos ----------------
const int BPM_MIN = 60;
const int BPM_MAX = 100;

// Histeresis de la clasificacion. Poner a false para clasificar directamente con 60 y 100 BPM
const bool USAR_HISTERESIS = true;
const int HISTERESIS_BPM = 3;                   // margen para salir de un estado
const unsigned long CONFIRMACION_MS = 3000;     // el cambio debe durar 3 s

// ---------------- Sonidos ----------------
const int TONO_NORMAL = 1500;  // Hz, pitido por latido en NORMAL
const int DUR_NORMAL  = 80;    // ms
const int TONO_BRADI  = 2000;  // Hz, tono continuo en BRADI
const int TONO_TAQUI  = 3000;  // Hz, tono continuo en TAQUI
const int DUR_AUTOTEST_LARGO = 300;  // ms, solo para el autotest
const int DUR_AUTOTEST_CORTO = 120;  // ms, solo para el autotest
bool tonoContinuoActivo = false;     // true mientras suena el tono de BRADI/TAQUI

// ---------------- LED de pulso y boton ----------------
const unsigned long DUR_PULSO_MS = 100;  // tiempo encendido del LED en cada latido
const unsigned long REBOTE_MS    = 50;   // filtro de rebotes del boton

bool silencio = false;          // true = sonido silenciado con el boton MUTE

// ---------------- Comunicacion serie opcional ----------------
const unsigned long SERIE_BAUDIOS = 115200;
const unsigned long REBOTE_SERIE_MS = 50;
bool serieActiva = false;
bool lecturaInterruptorSerie = HIGH;
unsigned long ultimoCambioSerie = 0;

// Contadores del Plotter:
float ecgMaxSerie = 0;
int contadorSerie = 0;
int contadorSerieSueltos = 0;

// ---------------- Parametros de deteccion ----------------
const unsigned long PERIODO_US     = 4000; // 250 muestras por segundo
const unsigned long REFRACTARIO_MS = 300;  // tras un latido se ignoran picos 300 ms (max. 200 BPM)
const unsigned long RR_MAX_MS      = 2000; // intervalos > 2 s (< 30 BPM) se descartan
const unsigned long SIN_LATIDO_MS  = 3000; // aviso si no hay picos durante 3 s
const float FRACCION_UMBRAL = 0.6;  // umbral superior
const float FRACCION_REARME = 0.35; // umbral inferior: histeresis
const unsigned long PICO_MIN_MS = 8;
const unsigned long PICO_MAX_MS = 160;
const float DECAIMIENTO     = 0.3;  // lo rapido que se adapta el umbral
const int   AMPLITUD_MINIMA = 40;   // si la señal varia menos que esto, es ruido

// ---------------- Adquisicion temporizada ----------------
// Timer1 en CTC: reloj de 16 MHz / 64 = 250 kHz; 1000 cuentas = 4 ms.
// Compare B dispara el ADC por hardware. La ISR guarda la conversion terminada.
// Cada palabra guarda el ADC de 10 bits y el estado de LO+/LO- en el bit 10.
// 64 posiciones de 2 bytes: 63 muestras utiles
const uint8_t N_MUESTRAS = 64;
const uint8_t MASCARA_MUESTRAS = N_MUESTRAS - 1;
const uint16_t FLAG_SUELTOS = 0x0400;
const uint16_t MASCARA_ADC = 0x03FF;
const unsigned long PERIODO_MS = PERIODO_US / 1000UL;
volatile uint16_t colaMuestras[N_MUESTRAS];
volatile uint8_t cabezaMuestras = 0;
volatile uint8_t colaLectura = 0;
volatile bool desbordamientoMuestras = false;
volatile unsigned long instanteUltimaMuestra = 0;
bool reiniciarFiltroPendiente = true;

enum ResultadoMuestra { SIN_MUESTRA, MUESTRA_LISTA, BUFFER_LLENO };

// ---------------- Filtro de media movil ----------------
// 5 muestras a 250 Hz = 20 ms = un periodo de 50 Hz: anula el ruido de la red electrica
const int N_MEDIA = 5;
int  bufferMedia[N_MEDIA];
int  idxMedia  = 0;
long sumaMedia = 0;

// ---------------- Promedio de intervalos RR ----------------
const int N_RR = 4;  // el BPM se calcula con los ultimos 4 intervalos RR
unsigned long rr[N_RR];
int idxRR = 0;
int nRR   = 0;

// ---------------- Estado ----------------
EstadoAdquisicion estadoAdquisicion = ADQ_MIDIENDO;
EstadoRitmo estadoRitmo = RITMO_INDETERMINADO;
Estado estado = MIDIENDO;  // derivado para la interfaz y las alarmas
// Ritmo confirmado y posible cambio pendiente de confirmar (histeresis)
EstadoRitmo ritmoConfirmado = RITMO_INDETERMINADO;
EstadoRitmo ritmoCandidato = RITMO_INDETERMINADO;
unsigned long inicioRitmoCandidato = 0;

float envMax = 0, envMin = 1023;
bool detectorArmado = false;
bool candidatoActivo = false;
float maximoCandidato = 0;
float nivelSalida = 0;
unsigned long inicioCandidato = 0;
unsigned long instanteMaximo = 0;
unsigned long ultimoLatido = 0;
bool hayLatido = false;  // no usar el valor 0 del reloj como centinela
unsigned long inicioMedida = 0;
unsigned long ultimoPulsoReal = 0;
bool pulsoActivo = false;
unsigned long ultimoControl = 0;
int bpm = 0;

// ---------------- Onda en la pantalla 1 ----------------
// La pantalla se divide en 16 columnas x 8 filas
// La onda ocupa las filas 3 a 7

const int ONDA_FILA0 = 3;             // primera fila de la onda (0-2 son el BPM)
const int ONDA_FILAS = 5;             // 5 filas de 8 px = 40 px de alto
const int ONDA_ALTO  = ONDA_FILAS * 8;
const int MUESTRAS_POR_PIXEL = 6;     // 6 muestras = 24 ms por pixel -> pantalla entera en 3 s

uint8_t colArriba[8], colAbajo[8];    // trozo vertical a pintar en cada una de las 8 columnas
int pixelEnBaldosa = 0;
int baldosaX = 0;
int grupoCont = 0;
float grupoMax = 0, grupoMin = 0;
int yAnterior = -1;
bool ondaBorrada = false;
// Cola de un bloque grafico, no de muestras ECG. 40 bytes de pixeles.
uint8_t ondaPendiente[ONDA_FILAS][8];
uint8_t columnaPendiente = 0;
uint8_t pasoOnda = 0;
uint8_t filaBorrado = ONDA_FILAS;
bool hayOndaPendiente = false;
const unsigned long I2C_TIMEOUT_US = 3000;
const unsigned long I2C_REINTENTO_MS = 1000;
bool pausaI2C = false;
unsigned long ultimoFalloI2C = 0;

// BPM de la pantalla 1: solo se redibuja si cambia
int bpmMostrado = -1;
unsigned long ultimoTexto = 0;

// ---------------- Pantalla 2 ----------------
// Solo conservamos el texto y la inversion de cada linea
struct LineaP2 {
  const char* texto;
  bool inverso;
};
LineaP2 objetivoP2[3];
LineaP2 mostradoP2[3];
int estadoP2 = -1;

// Declaraciones de las funciones de abajo
void iniciarAdquisicion();
ResultadoMuestra extraerMuestra(uint16_t &dato, unsigned long &instante);
void reiniciarPorDesbordamiento();
void reiniciarRR();
void reiniciarMedida();
void reiniciarDetector();
bool detectarPico(float ecg, unsigned long ahora, float &umbral);
void gestionarAlarmas(Estado previo, unsigned long ahora, bool latidoNuevo);
void autotest();
void configurarSerie(bool activar);
void leerInterruptorSerie(unsigned long ahora);
void registrarLatido(unsigned long ahora);
ResultadoECG procesarMuestra(uint16_t dato, unsigned long instante);
float filtrarMuestra(int crudo, unsigned long instante);
void clasificarMedida(unsigned long instante);
void reiniciarRitmo();
EstadoRitmo clasificarBPM(int valor, EstadoRitmo actual);
Estado estadoPresentacion();
void actualizarSalidas(Estado previo, unsigned long ahora, bool latidoNuevo);
void actualizarPulso(unsigned long ahora);
void servirControles(unsigned long ahora);
void prepararInterfaz(const ResultadoECG &r, Estado previo);
void enviarPlotter(const ResultadoECG &r);
void reiniciarPlotter();
void anadirMuestraOnda(float ecg);
void prepararBaldosaOnda();
bool servirOnda();
void servirPantallas(unsigned long ahora);
void reiniciarOnda();
bool actualizarTextos(unsigned long ahora);
void iniciarPantalla2();
bool pantalla2Tick();
void dibujarLineaP2(int i);
void prepararPantalla2(Estado e);
void ponerLineaP2(int i, const char* texto, bool inverso);
void leerBoton(unsigned long ahora);


// =====================================================================

void setup() {
  pinMode(PIN_INTERRUPTOR_SERIE, INPUT_PULLUP);
  lecturaInterruptorSerie = digitalRead(PIN_INTERRUPTOR_SERIE);
  ultimoCambioSerie = millis();
  configurarSerie(lecturaInterruptorSerie == LOW);

  pinMode(PIN_LO_MAS, INPUT);
  pinMode(PIN_LO_MENOS, INPUT);
  pinMode(PIN_LED_VERDE, OUTPUT);
  pinMode(PIN_LED_AZUL, OUTPUT);
  pinMode(PIN_LED_ROJO, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_PULSO, OUTPUT);
  pinMode(PIN_BOTON, INPUT_PULLUP);  // sin pulsar = HIGH, pulsado = LOW

  // Primero el autotest de LEDs y zumbador, sin tocar las pantallas
  autotest();

  // Activar un limite para que un fallo de bus no bloquee indefinidamente.
  Wire.begin();
  Wire.setWireTimeout(I2C_TIMEOUT_US, true);

  // Pantalla 1
  if (serieActiva) Serial.println(F("Iniciando pantalla 1..."));
  // U8x8 requiere la direccion I2C desplazada un bit (formato de 8 bits).
  pantalla.setI2CAddress(DIR_PANTALLA_1 << 1);
  pantalla.setBusClock(I2C_HZ);
  pantalla.begin();
  pantalla.setPowerSave(0);
  pantalla.setFont(u8x8_font_profont29_2x3_r);  // letra grande: 16 px de ancho x 24 de alto
  pantalla.clearDisplay();
  if (serieActiva) Serial.println(F("Pantalla 1 OK."));

  // Pantalla 2
  if (serieActiva) Serial.println(F("Iniciando pantalla 2..."));
  iniciarPantalla2();  // bus por software: no usa Wire ni su tiempo limite
  if (serieActiva) Serial.println(F("Pantalla 2 OK. Empieza la medida."));

  // El filtro se inicializa con la primera muestra con electrodos conectados.
  iniciarAdquisicion();
}

// Al arrancar enciende cada LED con su sonido para comprobar el montaje
void autotest() {
  if (serieActiva) Serial.println(F("=== AUTOTEST ==="));

  if (serieActiva) Serial.println(F("Verde (D5)"));
  digitalWrite(PIN_LED_VERDE, HIGH);
  delay(1000);
  digitalWrite(PIN_LED_VERDE, LOW);

  if (serieActiva) Serial.println(F("Azul (D6) + pitido largo"));
  digitalWrite(PIN_LED_AZUL, HIGH);
  tone(PIN_BUZZER, TONO_BRADI, DUR_AUTOTEST_LARGO); 
  delay(1000);
  digitalWrite(PIN_LED_AZUL, LOW);

  if (serieActiva) Serial.println(F("Rojo (D7) + pitido corto"));
  digitalWrite(PIN_LED_ROJO, HIGH);
  tone(PIN_BUZZER, TONO_TAQUI, DUR_AUTOTEST_CORTO);
  delay(1000);
  digitalWrite(PIN_LED_ROJO, LOW);

  // LED de pulso: 3 parpadeos, como tres latidos.
  // Si en vez de parpadear se queda fijo, esta mal conectado.
  if (serieActiva) Serial.println(F("LED de pulso (D13): 3 parpadeos"));
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED_PULSO, HIGH);
    delay(150);
    digitalWrite(PIN_LED_PULSO, LOW);
    delay(350);
  }
}

// ---------------- Adquisicion por hardware ----------------

void iniciarAdquisicion() {
  // Se llama una sola vez, al terminar el setup y las lecturas analogRead.
  // Timer1 queda dedicado al muestreo. Timer0 (millis) y Timer2 (tone) no se modifican. D10 sigue siendo una entrada digital (LO+).
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR1A = 0;
    TCCR1B = 0;   // detener Timer1 mientras se configura
    TIMSK1 = 0;   // no se necesitan interrupciones del temporizador
    TCNT1 = 0;
    OCR1A = (F_CPU / 64UL) * PERIODO_MS / 1000UL - 1;
    OCR1B = OCR1A;
    TIFR1 = _BV(OCF1A) | _BV(OCF1B) | _BV(TOV1);

    // ADC0 (A0), referencia AVcc (igual que analogRead por defecto).
    // ADTS = 101: Timer1 Compare Match B; prescaler ADC = 128.
    ADMUX = _BV(REFS0);
    ADCSRB = _BV(ADTS2) | _BV(ADTS0);
    ADCSRA = _BV(ADEN) | _BV(ADATE) | _BV(ADIE) | _BV(ADIF)
           | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
    DIDR0 |= _BV(ADC0D);

    cabezaMuestras = 0;
    colaLectura = 0;
    desbordamientoMuestras = false;
    instanteUltimaMuestra = millis();
    // Arranca Timer1 en CTC, prescaler 64. No se fuerza una conversion
    // manual: el primer compare B inicia la primera muestra periodica.
    TCCR1B = _BV(WGM12) | _BV(CS11) | _BV(CS10);
  }
}

ISR(ADC_vect) {
  // El ADC ha terminado una conversion disparada por Timer1.
  uint16_t dato = ADC;
  // Rearmar la fuente de autodisparo para el siguiente compare B.
  TIFR1 = _BV(OCF1B);
  instanteUltimaMuestra += PERIODO_MS;

  // D10 = PB2 (LO+), D11 = PB3 (LO-). Guardar su estado con la muestra.
  if (PINB & (_BV(PB2) | _BV(PB3))) dato |= FLAG_SUELTOS;

  uint8_t siguiente = (cabezaMuestras + 1) & MASCARA_MUESTRAS;
  if (desbordamientoMuestras || siguiente == colaLectura) {
    desbordamientoMuestras = true;
    return;  // no sobrescribir ni mezclar datos antes y despues de la perdida
  }
  colaMuestras[cabezaMuestras] = dato;
  cabezaMuestras = siguiente;
}

ResultadoMuestra extraerMuestra(uint16_t &dato, unsigned long &instante) {
  ResultadoMuestra resultado = SIN_MUESTRA;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (desbordamientoMuestras) {
      // Descartar la cola incompleta y reanudar con muestras nuevas.
      colaLectura = cabezaMuestras;
      desbordamientoMuestras = false;
      resultado = BUFFER_LLENO;
    } else if (colaLectura != cabezaMuestras) {
      dato = colaMuestras[colaLectura];
      uint8_t pendientes = (cabezaMuestras - colaLectura) & MASCARA_MUESTRAS;
      // Tiempo de adquisicion, no de procesamiento: conserva el RR aunque el loop se haya retrasado por una escritura I2C.
      instante = instanteUltimaMuestra - (unsigned long)(pendientes - 1) * PERIODO_MS;
      colaLectura = (colaLectura + 1) & MASCARA_MUESTRAS;
      resultado = MUESTRA_LISTA;
    }
  }
  return resultado;
}

void reiniciarPorDesbordamiento() {
  reiniciarMedida();
  reiniciarPlotter();
  estado = estadoPresentacion();
  silencio = false;
  noTone(PIN_BUZZER);
  tonoContinuoActivo = false;
  digitalWrite(PIN_LED_VERDE, LOW);
  digitalWrite(PIN_LED_AZUL, LOW);
  digitalWrite(PIN_LED_ROJO, LOW);
  digitalWrite(PIN_LED_PULSO, LOW);
  pulsoActivo = false;
  reiniciarOnda();  // solicita borrado diferido, sin I2C aqui
  ondaBorrada = true;
  bpmMostrado = -1;
  if (serieActiva) Serial.println(F("AVISO: desbordamiento ECG; medida reiniciada"));
}

// ---------------- Planificador cooperativo ----------------
void loop() {
  unsigned long ahoraReal = millis();
  servirControles(ahoraReal);
  actualizarPulso(ahoraReal);

  uint16_t dato;
  unsigned long instante;
  ResultadoMuestra resultado = extraerMuestra(dato, instante);
  if (resultado == BUFFER_LLENO) {
    reiniciarPorDesbordamiento();
    return;
  }
  if (resultado == SIN_MUESTRA) {
    gestionarAlarmas(estado, ahoraReal, false);
    servirPantallas(ahoraReal);
    return;
  }

  // Procesamiento: no hay escrituras I2C, UART ni GPIO en estas funciones.
  Estado previo = estado;
  ResultadoECG r = procesarMuestra(dato, instante);
  estado = estadoPresentacion();

  // Consumo del resultado por los subsistemas de salida.
  actualizarSalidas(previo, ahoraReal, r.latidoNuevo);
  prepararInterfaz(r, previo);
  enviarPlotter(r);
}

// ---------------- Procesamiento de la senal ----------------
ResultadoECG procesarMuestra(uint16_t dato, unsigned long instante) {
  ResultadoECG r = {0, 0, false, false};
  if (dato & FLAG_SUELTOS) {
    if (estadoAdquisicion != ADQ_SUELTOS) reiniciarMedida();
    estadoAdquisicion = ADQ_SUELTOS;
    estadoRitmo = RITMO_INDETERMINADO;
    return r;
  }
  r.conectados = true;
  r.ecg = filtrarMuestra(dato & MASCARA_ADC, instante);
  r.latidoNuevo = detectarPico(r.ecg, instante, r.umbral);

  bool rrPendiente = candidatoActivo && hayLatido &&
                     instanteMaximo - ultimoLatido <= RR_MAX_MS;
  if (hayLatido && instante - ultimoLatido > RR_MAX_MS && nRR > 0 && !rrPendiente)
    reiniciarRR();

  clasificarMedida(instante);
  return r;
}

float filtrarMuestra(int crudo, unsigned long instante) {
  if (reiniciarFiltroPendiente) {
    for (int i = 0; i < N_MEDIA; i++) bufferMedia[i] = crudo;
    sumaMedia = (long)crudo * N_MEDIA;
    idxMedia = 0;
    envMax = envMin = crudo;
    inicioMedida = instante;
    reiniciarFiltroPendiente = false;
  }
  sumaMedia += crudo - bufferMedia[idxMedia];
  bufferMedia[idxMedia] = crudo;
  idxMedia = (idxMedia + 1) % N_MEDIA;
  return sumaMedia / (float)N_MEDIA;
}

// Olvida el ritmo confirmado (al perder la medida no se conserva el antiguo).
void reiniciarRitmo() {
  ritmoConfirmado = RITMO_INDETERMINADO;
  ritmoCandidato = RITMO_INDETERMINADO;
}

// Clasifica unos BPM sabiendo en que estado estamos ahora
// Para SALIR del estado actual hay que pasar el limite con 3 BPM de margen:
//   NORMAL -> BRADI si < 57;   NORMAL -> TAQUI si > 103
//   BRADI  -> NORMAL si >= 63; TAQUI  -> NORMAL si <= 97
// Sin estado previo (primera medida) se usan los limites normales 60 y 100.
EstadoRitmo clasificarBPM(int valor, EstadoRitmo actual) {
  int minimo = BPM_MIN;
  int maximo = BPM_MAX;
  if (USAR_HISTERESIS) {
    if (actual == RITMO_NORMAL) { minimo -= HISTERESIS_BPM; maximo += HISTERESIS_BPM; }
    else if (actual == RITMO_BRADI) minimo += HISTERESIS_BPM;
    else if (actual == RITMO_TAQUI) maximo -= HISTERESIS_BPM;
  }
  if (valor < minimo) return RITMO_BRADI;
  if (valor > maximo) return RITMO_TAQUI;
  return RITMO_NORMAL;
}

void clasificarMedida(unsigned long instante) {
  estadoRitmo = RITMO_INDETERMINADO;
  if (instante - (hayLatido ? ultimoLatido : inicioMedida) >= SIN_LATIDO_MS) {
    estadoAdquisicion = ADQ_SIN_PICOS;
    reiniciarRitmo();  // la perdida de senal se avisa al momento
  } else if (nRR < N_RR) {
    estadoAdquisicion = ADQ_MIDIENDO;
    reiniciarRitmo();
  } else {
    estadoAdquisicion = ADQ_VALIDA;
    if (!USAR_HISTERESIS || ritmoConfirmado == RITMO_INDETERMINADO) {
      // Primera medida valida (o sin histeresis): se clasifica directamente.
      ritmoConfirmado = clasificarBPM(bpm, RITMO_INDETERMINADO);
      ritmoCandidato = RITMO_INDETERMINADO;
    } else {
      EstadoRitmo propuesto = clasificarBPM(bpm, ritmoConfirmado);
      if (propuesto == ritmoConfirmado) {
        ritmoCandidato = RITMO_INDETERMINADO;     
      } else if (propuesto != ritmoCandidato) {
        ritmoCandidato = propuesto;                // empieza a contar 3 s
        inicioRitmoCandidato = instante;
      } else if (instante - inicioRitmoCandidato >= CONFIRMACION_MS) {
        ritmoConfirmado = propuesto;               // se ha mantenido 3 s
        ritmoCandidato = RITMO_INDETERMINADO;
      }
    }
    estadoRitmo = ritmoConfirmado;
  }
}

Estado estadoPresentacion() {
  switch (estadoAdquisicion) {
    case ADQ_SUELTOS: return SUELTOS;
    case ADQ_SIN_PICOS: return SIN_PICOS;
    case ADQ_VALIDA:
      if (estadoRitmo == RITMO_BRADI) return BRADI;
      if (estadoRitmo == RITMO_TAQUI) return TAQUI;
      if (estadoRitmo == RITMO_NORMAL) return NORMAL;
      return MIDIENDO;
    default: return MIDIENDO;
  }
}

void reiniciarDetector() {
  detectorArmado = false;
  candidatoActivo = false;
  maximoCandidato = 0;
  nivelSalida = 0;
  inicioCandidato = 0;
  instanteMaximo = 0;
}

bool detectarPico(float ecg, unsigned long ahora, float &umbral) {
  // Las envolventes siguen a la senal sin cruzarla ni cruzarse entre si.
  envMax -= DECAIMIENTO;
  if (envMax < ecg) envMax = ecg;
  envMin += DECAIMIENTO;
  if (envMin > ecg) envMin = ecg;
  float amplitud = envMax - envMin;
  umbral = envMin + FRACCION_UMBRAL * amplitud;
  float inferior = envMin + FRACCION_REARME * amplitud;

  if (candidatoActivo) {
    unsigned long duracion = ahora - inicioCandidato;
    if (duracion > PICO_MAX_MS) {
      // No interpretar un escalon sostenido como un pico.
      candidatoActivo = false;
      detectorArmado = false;
      return false;
    }
    if (ecg > maximoCandidato) {
      maximoCandidato = ecg;
      instanteMaximo = ahora;
    }
    if (ecg <= nivelSalida) {
      candidatoActivo = false;
      detectorArmado = true;
      if (duracion >= PICO_MIN_MS &&
          (!hayLatido || instanteMaximo - ultimoLatido >= REFRACTARIO_MS)) {
        registrarLatido(instanteMaximo);
        return true;
      }
    }
    return false;
  }

  // Solo admitir un nuevo candidato tras haber vuelto al nivel inferior.
  if (ecg <= inferior) detectorArmado = true;
  if (detectorArmado && amplitud >= AMPLITUD_MINIMA && ecg > umbral) {
    detectorArmado = false;
    candidatoActivo = true;
    inicioCandidato = instanteMaximo = ahora;
    maximoCandidato = ecg;
    // Congelar el umbral inferior mientras dure el candidato.
    nivelSalida = inferior;
  }
  return false;
}

void registrarLatido(unsigned long ahora) {
  unsigned long intervalo = ahora - ultimoLatido;
  bool hayAnterior = hayLatido;
  ultimoLatido = ahora;
  hayLatido = true;

  if (!hayAnterior) return;
  if (intervalo < REFRACTARIO_MS || intervalo > RR_MAX_MS) {
    reiniciarRR();
    return;  // este pico es el inicio de una nueva secuencia RR
  }

  rr[idxRR] = intervalo;
  idxRR = (idxRR + 1) % N_RR;
  if (nRR < N_RR) nRR++;

  // No mostrar BPM parciales mientras el estado sea MIDIENDO.
  if (nRR < N_RR) return;
  unsigned long suma = 0;
  for (int i = 0; i < N_RR; i++) suma += rr[i];
  bpm = (60000UL * N_RR) / suma;

}

// Invalida la estimacion RR sin perder la referencia al ultimo pico.
void reiniciarRR() {
  memset(rr, 0, sizeof(rr));
  idxRR = 0;
  nRR = 0;
  bpm = 0;
}

// Reinicio completo cuando hay discontinuidad en las muestras.
void reiniciarMedida() {
  reiniciarRR();
  hayLatido = false;
  ultimoLatido = 0;
  reiniciarDetector();
  envMax = 0;
  envMin = 1023;
  idxMedia = 0;
  sumaMedia = 0;
  reiniciarFiltroPendiente = true;
  estadoAdquisicion = ADQ_MIDIENDO;
  estadoRitmo = RITMO_INDETERMINADO;
  reiniciarRitmo();
}

// ---------------- Salidas fisicas y alarmas ----------------
void actualizarSalidas(Estado previo, unsigned long ahora, bool latidoNuevo) {
  if (estado != previo) {
    digitalWrite(PIN_LED_VERDE, estado == NORMAL ? HIGH : LOW);
    digitalWrite(PIN_LED_AZUL, estado == BRADI ? HIGH : LOW);
    digitalWrite(PIN_LED_ROJO, estado == TAQUI ? HIGH : LOW);
  }
  if (estado == SUELTOS && pulsoActivo) {
    digitalWrite(PIN_LED_PULSO, LOW);
    pulsoActivo = false;
  }
  if (latidoNuevo) {
    digitalWrite(PIN_LED_PULSO, HIGH);
    ultimoPulsoReal = ahora;
    pulsoActivo = true;
  }
  gestionarAlarmas(previo, ahora, latidoNuevo);
}

void actualizarPulso(unsigned long ahora) {
  if (pulsoActivo && ahora - ultimoPulsoReal >= DUR_PULSO_MS) {
    digitalWrite(PIN_LED_PULSO, LOW);
    pulsoActivo = false;
  }
}

// Sonidos:
//   NORMAL : pitido corto con cada latido detectado
//   BRADI  : tono continuo grave mientras dure el estado
//   TAQUI  : tono continuo agudo mientras dure el estado
//   resto  : silencio (SIN PICOS solo avisa en pantalla)
void gestionarAlarmas(Estado previo, unsigned long ahora, bool latidoNuevo) {
  (void)ahora;
  if (estado != previo) {
    // Cambio de estado: se corta el sonido anterior y se cancela el MUTE.
    noTone(PIN_BUZZER);
    tonoContinuoActivo = false;
    if (silencio) {
      silencio = false;
      if (serieActiva) Serial.println(F("Cambio de estado: MUTE cancelado"));
    }
    if (estado == SIN_PICOS && serieActiva)
      Serial.println(F("AVISO: sin picos detectados; revisar senal"));
  }
  if (silencio) return;
  if (estado == BRADI || estado == TAQUI) {
    // tone() sin duracion suena hasta noTone(). Solo se arranca una vez, para no reiniciarlo en cada vuelta del loop.
    if (!tonoContinuoActivo) {
      tone(PIN_BUZZER, estado == BRADI ? TONO_BRADI : TONO_TAQUI);
      tonoContinuoActivo = true;
    }
  } else if (estado == NORMAL && latidoNuevo) {
    tone(PIN_BUZZER, TONO_NORMAL, DUR_NORMAL);
  }
}

// ---------------- Preparacion de la interfaz (sin I2C) ----------------
void prepararInterfaz(const ResultadoECG &r, Estado previo) {
  if ((previo == SUELTOS && r.conectados) ||
      (previo != SUELTOS && !r.conectados)) reiniciarPlotter();
  if (r.conectados) {
    ondaBorrada = false;
    anadirMuestraOnda(r.ecg);
  } else if (!ondaBorrada) {
    reiniciarOnda();
    ondaBorrada = true;
  }
}

// ---------------- Onda (pantalla 1) ----------------

void reiniciarOnda() {
  pixelEnBaldosa = 0;
  baldosaX = 0;
  grupoCont = 0;
  yAnterior = -1;
  hayOndaPendiente = false;
  filaBorrado = 0;
}

// Convierte un valor del ECG en una fila de pixel (0 = arriba)
int escalarY(float v, float bajo, float alto) {
  int y = (int)((alto - v) / (alto - bajo) * (ONDA_ALTO - 1));
  if (y < 0) y = 0;
  if (y > ONDA_ALTO - 1) y = ONDA_ALTO - 1;
  return y;
}

void anadirMuestraOnda(float ecg) {
  // Cada pixel horizontal resume 6 muestras: se guarda su maximo y su minimo
  // para que los picos R no se pierdan
  if (grupoCont == 0) { grupoMax = ecg; grupoMin = ecg; }
  else {
    if (ecg > grupoMax) grupoMax = ecg;
    if (ecg < grupoMin) grupoMin = ecg;
  }
  if (++grupoCont < MUESTRAS_POR_PIXEL) return;
  grupoCont = 0;

  // Escala automatica a partir de las envolventes de la senal
  float rango = envMax - envMin;
  if (rango < AMPLITUD_MINIMA) rango = AMPLITUD_MINIMA;
  float bajo = envMin - 0.15 * rango;
  float alto = envMax + 0.15 * rango;

  int yArriba = escalarY(grupoMax, bajo, alto);
  int yAbajo  = escalarY(grupoMin, bajo, alto);
  int yCentro = (yArriba + yAbajo) / 2;

  // Unir con el pixel anterior para que la linea sea continua
  if (yAnterior >= 0) {
    if (yAnterior < yArriba) yArriba = yAnterior;
    if (yAnterior > yAbajo)  yAbajo  = yAnterior;
  }
  yAnterior = yCentro;

  colArriba[pixelEnBaldosa] = yArriba;
  colAbajo[pixelEnBaldosa]  = yAbajo;

  if (++pixelEnBaldosa >= 8) {
    prepararBaldosaOnda();
    pixelEnBaldosa = 0;
    baldosaX = (baldosaX + 1) % 16;
  }
}

// Prepara una columna de 8 pixeles, sin transmitirla al OLED.
void prepararBaldosaOnda() {
  if (hayOndaPendiente) {
    // La interfaz va atrasada. Descartar solo la grafica antigua y limpiar
    // el barrido antes de mostrar la nueva. Nunca descartar muestras ECG.
    filaBorrado = 0;
  }
  for (int f = 0; f < ONDA_FILAS; f++) {
    int yInicio = f * 8;
    for (int i = 0; i < 8; i++) {
      uint8_t columna = 0;
      for (int bit = 0; bit < 8; bit++) {
        int y = yInicio + bit;
        if (y >= colArriba[i] && y <= colAbajo[i]) columna |= (1 << bit);
      }
      ondaPendiente[f][i] = columna;
    }
  }
  columnaPendiente = baldosaX;
  pasoOnda = 0;
  hayOndaPendiente = true;
}

// Una operacion gráfica por turno. Cuando las dos baldosas son contiguas,
// se dibujan juntas (la curva y el hueco que borra por delante).
bool servirOnda() {
  if (filaBorrado < ONDA_FILAS) {
    pantalla.clearLine(ONDA_FILA0 + filaBorrado++);
    return true;
  }
  if (!hayOndaPendiente) return false;
  if (columnaPendiente < 15) {
    uint8_t tiles[16] = {0};
    memcpy(tiles, ondaPendiente[pasoOnda], 8);
    pantalla.drawTile(columnaPendiente, ONDA_FILA0 + pasoOnda, 2, tiles);
    if (++pasoOnda == ONDA_FILAS) hayOndaPendiente = false;
  } else {
    // Al pasar de la columna 15 a la 0, no son contiguas.
    if (pasoOnda < ONDA_FILAS) {
      pantalla.drawTile(15, ONDA_FILA0 + pasoOnda, 1, ondaPendiente[pasoOnda]);
    } else {
      uint8_t vacia[8] = {0};
      pantalla.drawTile(0, ONDA_FILA0 + pasoOnda - ONDA_FILAS, 1, vacia);
    }
    if (++pasoOnda == 2 * ONDA_FILAS) hayOndaPendiente = false;
  }
  return true;
}

// ---------------- BPM (pantalla 1) ----------------

bool actualizarTextos(unsigned long ahora) {
  if (bpm == bpmMostrado) return false;
  // La pérdida de medida se muestra sin esperar el refresco de 500 ms.
  if (bpm > 0 && ahora - ultimoTexto < 500) return false;
  ultimoTexto = ahora;

  char linea[8];
  if (bpm > 0) snprintf(linea, sizeof(linea), "%3d BPM", bpm);
  else         snprintf(linea, sizeof(linea), "--- BPM");
  pantalla.drawString(0, 0, linea);  // 7 caracteres x 2 baldosas = 14 de 16
  bpmMostrado = bpm;
  return true;
}

// ---------------- Pantalla 2: estado del ritmo ----------------

void iniciarPantalla2() {
  // Bus por spftware rápido
  pantalla2.setI2CAddress(DIR_PANTALLA_2 << 1);
  pantalla2.begin();
  pantalla2.setPowerSave(0);
  pantalla2.clearDisplay();

  for (int i = 0; i < 3; i++) {
    objetivoP2[i].texto = "";
    objetivoP2[i].inverso = false;
    mostradoP2[i].texto = NULL;  // obliga a dibujar el primer estado
  }
  estadoP2 = -1;
}

void ponerLineaP2(int i, const char* texto, bool inverso) {
  objetivoP2[i].texto = texto;
  objetivoP2[i].inverso = inverso;
}

// Decide que debe verse en la pantalla 2 segun el estado
void prepararPantalla2(Estado e) {
  switch (e) {
    case NORMAL:
      ponerLineaP2(0, "RITMO", false);
      ponerLineaP2(1, "ESTABLE", false);
      if (silencio) ponerLineaP2(2, "SILENCIADA", false);
      else          ponerLineaP2(2, "SIN ALARMA", false);
      break;
    case BRADI:
      ponerLineaP2(0, "BRADI-", true);
      ponerLineaP2(1, "CARDIA", true);
      if (silencio) ponerLineaP2(2, "SILENCIADA", false);
      else          ponerLineaP2(2, "ALARMA ACTIVA", true);
      break;
    case TAQUI:
      ponerLineaP2(0, "TAQUI-", true);
      ponerLineaP2(1, "CARDIA", true);
      if (silencio) ponerLineaP2(2, "SILENCIADA", false);
      else          ponerLineaP2(2, "ALARMA ACTIVA", true);
      break;
    case SIN_PICOS:
      ponerLineaP2(0, "SIN", true);
      ponerLineaP2(1, "PICOS", true);
      ponerLineaP2(2, "REVISAR SENAL", true);  // sin sonido: no hay MUTE
      break;
    case SUELTOS:
      ponerLineaP2(0, "SIN", false);
      ponerLineaP2(1, "SENAL", false);
      ponerLineaP2(2, "SIN ALARMA", false);
      break;
    default:  // MIDIENDO
      ponerLineaP2(0, "MIDIENDO", false);
      ponerLineaP2(1, "...", false);
      ponerLineaP2(2, "SIN ALARMA", false);
      break;
  }
}

// Dibuja una linea centrada
void dibujarLineaP2(int i) {
  const LineaP2 &L = objetivoP2[i];
  uint8_t fila = i < 2 ? i * 3 : 6;
  uint8_t ancho = i < 2 ? 2 : 1;
  uint8_t alto = i < 2 ? 3 : 2;
  uint8_t maxCar = 16 / ancho;
  uint8_t n = strlen(L.texto);
  if (n > maxCar) n = maxCar;
  uint8_t margen = ((16 - n * ancho) / 2) % ancho;
  uint8_t celdas = (16 - 2 * margen) / ancho;
  char linea[17];
  memset(linea, ' ', celdas);
  memcpy(linea + (celdas - n) / 2, L.texto, n);
  linea[celdas] = '\0';
  pantalla2.setFont(i < 2 ? u8x8_font_profont29_2x3_r : u8x8_font_8x13B_1x2_r);
  pantalla2.setInverseFont(L.inverso ? 1 : 0);
  pantalla2.drawString(margen, fila, linea);
  if (margen) {
    uint8_t baldosa[8];
    memset(baldosa, L.inverso ? 0xFF : 0, sizeof(baldosa));
    for (uint8_t r = 0; r < alto; r++) {
      pantalla2.drawTile(0, fila + r, 1, baldosa);
      pantalla2.drawTile(15, fila + r, 1, baldosa);
    }
  }
}

bool pantalla2Tick() {
  int clave = (int)estado * 2 + (silencio ? 1 : 0);
  if (clave != estadoP2) {
    prepararPantalla2(estado);
    estadoP2 = clave;
  }
  for (int i = 0; i < 3; i++) {
    if (!mostradoP2[i].texto || mostradoP2[i].inverso != objetivoP2[i].inverso ||
        strcmp(mostradoP2[i].texto, objetivoP2[i].texto) != 0) {
      dibujarLineaP2(i);
      mostradoP2[i] = objetivoP2[i];
      return true;
    }
  }
  return false;
}

void servirPantallas(unsigned long ahora) {
  if (pausaI2C && ahora - ultimoFalloI2C < I2C_REINTENTO_MS) return;
  pausaI2C = false;
  // Prioridad: BPM y estado/alarma; la onda es secundaria.
  bool escrito = actualizarTextos(ahora);
  if (!escrito) escrito = pantalla2Tick();
  if (!escrito) escrito = servirOnda();
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    pausaI2C = true;
    ultimoFalloI2C = millis();
    bpmMostrado = -1;
    for (int i = 0; i < 3; i++) mostradoP2[i].texto = NULL;
    reiniciarOnda();
    if (serieActiva) Serial.println(F("AVISO: timeout I2C; reintento de pantallas"));
  }
}

// Comunicación serie y Plotter:
void reiniciarPlotter() {
  ecgMaxSerie = 0;
  contadorSerie = 0;
  contadorSerieSueltos = 0;
}

void enviarPlotter(const ResultadoECG &r) {
  if (!serieActiva) return;
  if (!r.conectados) {
    if (++contadorSerieSueltos >= 10) {
      Serial.println(F("ECG:0,Umbral:0,BPM:0"));
      contadorSerieSueltos = 0;
    }
    return;
  }
  if (r.ecg > ecgMaxSerie) ecgMaxSerie = r.ecg;
  if (++contadorSerie >= 10) {
    Serial.print(F("ECG:")); Serial.print(ecgMaxSerie, 0);
    Serial.print(F(",Umbral:")); Serial.print(r.umbral, 0);
    Serial.print(F(",BPM:")); Serial.println(bpm);
    ecgMaxSerie = 0;
    contadorSerie = 0;
  }
}

void configurarSerie(bool activar) {
  if (activar == serieActiva) return;

  // No arrastrar muestras parciales de una sesion a otra.
  reiniciarPlotter();

  if (activar) {
    Serial.begin(SERIE_BAUDIOS);
    serieActiva = true;
  } else {
    serieActiva = false;
    // En Arduino UNO, end() espera a que termine la transmision pendiente.
    Serial.end();
  }
}

void leerInterruptorSerie(unsigned long ahora) {
  bool lectura = digitalRead(PIN_INTERRUPTOR_SERIE);
  if (lectura != lecturaInterruptorSerie) {
    lecturaInterruptorSerie = lectura;
    ultimoCambioSerie = ahora;
  }

  // Aceptar el cambio solo si la entrada ha permanecido estable 50 ms.
  if (ahora - ultimoCambioSerie >= REBOTE_SERIE_MS) {
    configurarSerie(lecturaInterruptorSerie == LOW);
  }
}

// Controles independientes del ADC:
void servirControles(unsigned long ahora) {
  if (ahora - ultimoControl < PERIODO_MS) return;
  ultimoControl = ahora;
  leerInterruptorSerie(ahora);
  leerBoton(ahora);
}

// Botón de silencio:
// Con INPUT_PULLUP: sin pulsar se lee HIGH, pulsado se lee LOW.
// Actúa en NORMAL, BRADI y TAQUI (los estados que pueden sonar).
// Al quitar el MUTE, gestionarAlarmas() vuelve a arrancar el tono continuo (BRADI/TAQUI) o pita en el siguiente latido (NORMAL).
void leerBoton(unsigned long ahora) {
  static bool lecturaAnterior = HIGH;
  static bool estadoEstable = HIGH;
  static unsigned long ultimoCambio = 0;

  bool lectura = digitalRead(PIN_BOTON);
  if (lectura != lecturaAnterior) {
    lecturaAnterior = lectura;
    ultimoCambio = ahora;
  }
  if (lectura == estadoEstable || ahora - ultimoCambio < REBOTE_MS) return;
  estadoEstable = lectura;

  if (estadoEstable == LOW) {  // flanco de pulsacion validado
    if (estado == NORMAL || estado == BRADI || estado == TAQUI) {
      silencio = !silencio;
      if (silencio) {
        noTone(PIN_BUZZER);
        tonoContinuoActivo = false;
        if (serieActiva) Serial.println(F("Boton: MUTE activado"));
      } else {
        if (serieActiva) Serial.println(F("Boton: sonido reactivado"));
      }
    } else {
      if (serieActiva) Serial.println(F("Boton: en este estado no hay sonido"));
    }
  }
}
