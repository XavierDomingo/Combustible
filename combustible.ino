#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_PCD8544.h>

// Configuración de pines Pantalla Nokia 5110 (Software SPI)
Adafruit_PCD8544 display = Adafruit_PCD8544(7, 6, 5, 4, 3);

// Configuración de pines de entrada
const int PIN_SENSOR = A0; // Entrada analógica del sensor de nivel (0.5V a 4.5V)
const int boton1     = 2;  // Pin 2 con pull-up interno

// Variables del proyecto
float consumo = 0.0;           // Valor calculado en l/h (Mitad izquierda)
float litros  = 0.0;           // Valor actual en litros (Mitad derecha)
const int MAX_LITROS = 48;     // Capacidad máxima del tanque (49 puntos: 0 a 48 litros)

// Rango de voltaje del sensor
const float VOLTAJE_MIN = 0.50;
const float VOLTAJE_MAX = 4.50;

// Tabla de calibración: voltaje esperado para cada litro (índice 0 = 0L, índice 48 = 48L)
float tablaVoltajes[MAX_LITROS + 1];

// Variables para filtrado de voltaje y temporización de lectura (300 ms)
float voltajeFiltrado = 0.50;
bool primeraLectura = true;
const float FACTOR_FILTRO = 0.25;

unsigned long tiempoLecturaAnterior = 0;
const unsigned long intervaloLectura = 300; // Lectura en A0 cada 300 ms

// Variables para el cálculo de consumo (litros/hora)
float litrosReferencia = 0.0;
bool referenciaInicializada = false;
unsigned long tiempoConsumoAnterior = 0;
const unsigned long intervaloCalculoConsumo = 10000; // Ventana de 10 segundos (10000 ms)
const float FACTOR_FILTRO_CONSUMO = 0.30;            // Suavizado de la lectura de l/h

// Variables para refresco de pantalla (250 ms)
unsigned long tiempoPantallaAnterior = 0;
const unsigned long intervaloPantalla = 250;

// Variables para antirrebote de boton1
int estadoBotonAnterior = HIGH;
unsigned long ultimoTiempoBoton = 0;
const unsigned long retardoAntirrebote = 50;

void setup() {
  pinMode(boton1, INPUT_PULLUP);

  // Rellenar la tabla de calibración por defecto (0.5V a 4.5V repartidos en 48 litros)
 // for (int i = 0; i <= MAX_LITROS; i++) {
  //  tablaVoltajes[i] = VOLTAJE_MIN + ((VOLTAJE_MAX - VOLTAJE_MIN) * i / (float)MAX_LITROS);
  //}
  //tabla de voltajes (ordinal posición son litros y lectura en test. 0 litros = 0.50v, 1 litro = 0.58volt....)
  //                          1 lt  2lt   3lt   4lt   5lt   6lt   7lt   8lt   9lt   10lt  11lt  12lt  13lt  14lt  15lt  16lt  17lt  18lt  19lt 20lt  21lt  22lt  23lt  24lt  25lt 26lt  27lt  28lt  29lt  30lt  31lt 32lt  33lt  34lt  35lt  36lt  37lt 38lt  39lt  40lt  41lt  42lt  43lt 44lt  45lt  46lt  47lt  48lt  49lt 
  float tablaVoltajes[49] = { 0.50, 0.58, 0.67, 0.74, 0.83, 0.92, 0.99, 1.08, 1.17, 1.25, 1.33, 1.42, 1.50, 1.58, 1.67, 1.75, 1.83, 1.92, 2.0, 2.08, 2.17, 2.25, 2.33, 2.42, 2.5, 2.58, 2.67, 2.75, 2.83, 2.92, 3.0, 3.08, 3.17, 3.25, 3.33, 3.42, 3.5, 3.58, 3.67, 3.75, 3.83, 3.92, 4.0, 4.08, 4.17, 4.25, 4.22, 4.42, 4.45};

  display.begin();
  display.setContrast(58);
  display.clearDisplay();
  display.display();
}

void loop() {
  unsigned long tiempoActual = millis();

  // 1. GESTIÓN DE BOTON1
  leerBoton(tiempoActual);

  // 2. LECTURA Y FILTRADO DE A0 CADA 300 ms
  if (tiempoActual - tiempoLecturaAnterior >= intervaloLectura) {
    tiempoLecturaAnterior = tiempoActual;

    float voltajeActual = leerVoltajeFiltrado();
    litros = interpolarLitrosDesdeTabla(voltajeActual);

    // Guardar el nivel inicial en el primer ciclo tras arrancar
    if (!referenciaInicializada) {
      litrosReferencia = litros;
      tiempoConsumoAnterior = tiempoActual;
      referenciaInicializada = true;
    }
  }

  // 3. CÁLCULO DE CONSUMO (LITROS/HORA) CADA 10 SEGUNDOS
  if (referenciaInicializada && (tiempoActual - tiempoConsumoAnterior >= intervaloCalculoConsumo)) {
    unsigned long deltaTiempoMs = tiempoActual - tiempoConsumoAnterior;
    tiempoConsumoAnterior = tiempoActual;

    calcularConsumoPorHora(deltaTiempoMs);
  }

  // 4. REFRESCO DE PANTALLA CADA 250 ms
  if (tiempoActual - tiempoPantallaAnterior >= intervaloPantalla) {
    tiempoPantallaAnterior = tiempoActual;
    actualizarPantalla();
  }
}

/**
 * Calcula los litros/hora a partir de la caída de nivel en el intervalo transcurrido
 */
void calcularConsumoPorHora(unsigned long deltaTiempoMs) {
  float diferenciaLitros = litrosReferencia - litros;

  // Actualizar referencia para el siguiente ciclo
  litrosReferencia = litros;

  // Si diferenciaLitros <= 0, el nivel subió (repostaje/oleaje) o no bajó nada
  if (diferenciaLitros <= 0.005) {
    // Vamos reduciendo gradualmente el consumo hacia 0 si el motor está parado
    consumo = consumo * (1.0 - FACTOR_FILTRO_CONSUMO);
    if (consumo < 0.1) consumo = 0.0;
    return;
  }

  // Convertir milisegundos transcurridos a horas (1 hora = 3,600,000 ms)
  float horasTranscurridas = deltaTiempoMs / 3600000.0;

  // Consumo instantáneo en este intervalo (litros / horas)
  float consumoInstantaneo = diferenciaLitros / horasTranscurridas;

  // Aplicar filtro exponencial para estabilizar el valor mostrado
  if (consumo == 0.0) {
    consumo = consumoInstantaneo;
  } else {
    consumo = (FACTOR_FILTRO_CONSUMO * consumoInstantaneo) + ((1.0 - FACTOR_FILTRO_CONSUMO) * consumo);
  }
}

/**
 * Lee el pin A0 con sobremuestreo (16 lecturas) y aplica filtro exponencial (EMA)
 */
float leerVoltajeFiltrado() {
  long sumaADC = 0;
  const int NUM_MUESTRAS = 16;

  for (int i = 0; i < NUM_MUESTRAS; i++) {
    sumaADC += analogRead(PIN_SENSOR);
  }

  float promedioADC = sumaADC / (float)NUM_MUESTRAS;
  float voltajeCrudo = (promedioADC * 5.0) / 1023.0;
  voltajeCrudo = constrain(voltajeCrudo, VOLTAJE_MIN, VOLTAJE_MAX);

  if (primeraLectura) {
    voltajeFiltrado = voltajeCrudo;
    primeraLectura = false;
  } else {
    voltajeFiltrado = (FACTOR_FILTRO * voltajeCrudo) + ((1.0 - FACTOR_FILTRO) * voltajeFiltrado);
  }

  return voltajeFiltrado;
}

/**
 * Busca el voltaje en tablaVoltajes[] e interpola linealmente entre los dos litros adyacentes
 */
float interpolarLitrosDesdeTabla(float v) {
  if (v <= tablaVoltajes[0]) return 0.0;
  if (v >= tablaVoltajes[MAX_LITROS]) return (float)MAX_LITROS;

  for (int i = 0; i < MAX_LITROS; i++) {
    float vInferior = tablaVoltajes[i];
    float vSuperior = tablaVoltajes[i + 1];

    if (v >= vInferior && v <= vSuperior) {
      float rangoVoltaje = vSuperior - vInferior;
      if (rangoVoltaje <= 0.0001) return (float)i;

      float fraccion = (v - vInferior) / rangoVoltaje;
      return (float)i + fraccion;
    }
  }

  return 0.0;
}

/**
 * Lectura de boton1 con filtro antirrebote (debounce)
 */
void leerBoton(unsigned long tiempoActual) {
  int lectura = digitalRead(boton1);

  if (lectura != estadoBotonAnterior) {
    ultimoTiempoBoton = tiempoActual;
  }

  if ((tiempoActual - ultimoTiempoBoton) > retardoAntirrebote) {
    static int estadoConfirmado = HIGH;
    if (lectura != estadoConfirmado) {
      estadoConfirmado = lectura;

      if (estadoConfirmado == LOW) {
        // Reiniciar filtros y referencias al pulsar boton1
        primeraLectura = true;
        referenciaInicializada = false;
        consumo = 0.0;
      }
    }
  }

  estadoBotonAnterior = lectura;
}

void actualizarPantalla() {
  display.clearDisplay();
  display.setTextColor(BLACK);

  // ==========================================
  // 1. MITAD IZQUIERDA (X: 0 a 41) -> CONSUMO
  // ==========================================
  display.setTextSize(1);
  display.setCursor(0, 2);
  display.print("litro/h");

  display.setTextSize(2);
  display.setCursor(0, 15);
  if (consumo >= 100.0) {
    display.setTextSize(1);
    display.setCursor(4, 19);
  }
  display.print(consumo, 1);

  // Línea 3: Cálculo en Horas y Minutos (Y=38)
  display.setTextSize(1);
  display.setCursor(0, 38);

  if (consumo > 0.05) {
    float horasTotales = litros / consumo;

    int horas = (int)horasTotales;
    int minutos = round((horasTotales - horas) * 60.0);

    if (minutos >= 60) {
      horas++;
      minutos = 0;
    }

    char textoTiempo[10];
    if (horas > 99) {
      snprintf(textoTiempo, sizeof(textoTiempo), "+99h");
    } else {
      snprintf(textoTiempo, sizeof(textoTiempo), "%dh%02dm", horas, minutos);
    }
    display.print(textoTiempo);
  } else {
    display.print("--h--m");
  }

  // ==========================================
  // 2. MITAD DERECHA (X: 46 a 83) -> BARRA %
  // ==========================================
  int barraX = 46;
  int barraY = 2;
  int barraAncho = 36;
  int barraAlto = 44;

  display.drawRect(barraX, barraY, barraAncho, barraAlto, BLACK);

  float porcentaje = (litros / (float)MAX_LITROS) * 100.0;
  porcentaje = constrain(porcentaje, 0.0, 100.0);

  int altoInteriorMax = barraAlto - 2;
  int altoRelleno = round((porcentaje / 100.0) * altoInteriorMax);

  if (altoRelleno > 0) {
    int yInicioRelleno = (barraY + barraAlto - 1) - altoRelleno;
    display.fillRect(barraX + 1, yInicioRelleno, barraAncho - 2, altoRelleno, BLACK);
  }

  // ==========================================
  // 3. TEXTO CENTRADO DENTRO DE LA BARRA
  // ==========================================
  char textoLitros[8];
  dtostrf(litros, 1, 1, textoLitros);

  int anchoTexto = strlen(textoLitros) * 6;
  int textoX = barraX + (barraAncho - anchoTexto) / 2;
  int textoY = barraY + (barraAlto - 8) / 2;

  display.fillRect(textoX - 2, textoY - 2, anchoTexto + 3, 11, WHITE);
  display.setTextSize(1);
  display.setTextColor(BLACK);
  display.setCursor(textoX, textoY);
  display.print(textoLitros);

  display.display();
}