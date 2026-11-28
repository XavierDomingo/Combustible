#include <SPI.h>
#include <EEPROM.h>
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
const int MAX_LITROS = 48;     // Capacidad máxima del tanque (49 puntos: índice 0 = 0L a índice 48 = 48L)

// Rango de voltaje del sensor
const float VOLTAJE_MIN = 0.50;
const float VOLTAJE_MAX = 4.50;

// Tabla de voltajes por defecto (índice 0 = 0 litros ... índice 48 = 48 litros)
// Se usará automáticamente si no hay una calibración guardada en la EEPROM
float tablaVoltajes[MAX_LITROS + 1] = {
  0.50, 0.58, 0.67, 0.74, 0.83, 0.92, 0.99, 1.08, 1.17, 1.25,
  1.33, 1.42, 1.50, 1.58, 1.67, 1.75, 1.83, 1.92, 2.00, 2.08,
  2.17, 2.25, 2.33, 2.42, 2.50, 2.58, 2.67, 2.75, 2.83, 2.92,
  3.00, 3.08, 3.17, 3.25, 3.33, 3.42, 3.50, 3.58, 3.67, 3.75,
  3.83, 3.92, 4.00, 4.08, 4.17, 4.25, 4.22, 4.42, 4.45
};

// Configuración EEPROM
const int EEPROM_ADDR_FIRMA = 0;      // Dirección para comprobar si hay calibración guardada
const int EEPROM_ADDR_TABLA = 4;      // Dirección donde empieza tablaVoltajes[]
const uint32_t FIRMA_VALIDA = 0xCAFE2026;

// Variables de estado de calibración
bool modoCalibracion = false;
int litroCalibrando = 0;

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
const unsigned long intervaloCalculoConsumo = 10000; // Ventana de 10 segundos
const float FACTOR_FILTRO_CONSUMO = 0.30;

// Variables para refresco de pantalla (250 ms)
unsigned long tiempoPantallaAnterior = 0;
const unsigned long intervaloPantalla = 250;

// Variables para gestión de pulsación corta / larga de boton1
int estadoBotonAnterior = HIGH;
int estadoConfirmado = HIGH;
unsigned long ultimoTiempoRebote = 0;
unsigned long tiempoInicioPulsacion = 0;
bool pulsacionLargaEjecutada = false;
const unsigned long retardoAntirrebote = 50;

void setup() {
  pinMode(boton1, INPUT_PULLUP);

  // Si existe calibración válida en EEPROM, sobrescribe tablaVoltajes;
  // si no, conserva la tabla declarada arriba por defecto.
  cargarTablaEEPROM();

  display.begin();
  display.setContrast(58);
  display.clearDisplay();
  display.display();
}

void loop() {
  unsigned long tiempoActual = millis();

  // 1. GESTIÓN DE BOTON1 (Pulsación corta y larga)
  gestionarBoton(tiempoActual);

  // 2. LECTURA Y FILTRADO DE A0 CADA 300 ms
  if (tiempoActual - tiempoLecturaAnterior >= intervaloLectura) {
    tiempoLecturaAnterior = tiempoActual;

    float voltajeActual = leerVoltajeFiltrado();

    if (!modoCalibracion) {
      litros = interpolarLitrosDesdeTabla(voltajeActual);

      if (!referenciaInicializada) {
        litrosReferencia = litros;
        tiempoConsumoAnterior = tiempoActual;
        referenciaInicializada = true;
      }
    }
  }

  // 3. CÁLCULO DE CONSUMO (Solo en modo normal)
  if (!modoCalibracion && referenciaInicializada && (tiempoActual - tiempoConsumoAnterior >= intervaloCalculoConsumo)) {
    unsigned long deltaTiempoMs = tiempoActual - tiempoConsumoAnterior;
    tiempoConsumoAnterior = tiempoActual;
    calcularConsumoPorHora(deltaTiempoMs);
  }

  // 4. REFRESCO DE PANTALLA CADA 250 ms
  if (tiempoActual - tiempoPantallaAnterior >= intervaloPantalla) {
    tiempoPantallaAnterior = tiempoActual;

    if (modoCalibracion) {
      actualizarPantallaCalibracion();
    } else {
      actualizarPantalla();
    }
  }
}

/**
 * Carga la tabla desde EEPROM solo si existe la firma válida.
 * Si no hay firma válida, mantiene intacta la tabla por defecto definida en el código.
 */
void cargarTablaEEPROM() {
  uint32_t firmaLeida = 0;
  EEPROM.get(EEPROM_ADDR_FIRMA, firmaLeida);

  if (firmaLeida == FIRMA_VALIDA) {
    EEPROM.get(EEPROM_ADDR_TABLA, tablaVoltajes);
  }
}

/**
 * Guarda la tabla calibrada en EEPROM
 */
void guardarTablaEEPROM() {
  EEPROM.put(EEPROM_ADDR_FIRMA, FIRMA_VALIDA);
  EEPROM.put(EEPROM_ADDR_TABLA, tablaVoltajes);

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(BLACK);
  display.setCursor(10, 16);
  display.print("CALIBRACION");
  display.setCursor(16, 28);
  display.print("GUARDADA!");
  display.display();
}

/**
 * Detecta pulsación corta (grabar litro / reiniciar consumo) y larga (entrar / salir calibración)
 */
void gestionarBoton(unsigned long tiempoActual) {
  int lectura = digitalRead(boton1);

  if (lectura != estadoBotonAnterior) {
    ultimoTiempoRebote = tiempoActual;
  }

  if ((tiempoActual - ultimoTiempoRebote) > retardoAntirrebote) {
    if (lectura != estadoConfirmado) {
      estadoConfirmado = lectura;

      if (estadoConfirmado == LOW) {
        tiempoInicioPulsacion = tiempoActual;
        pulsacionLargaEjecutada = false;
      } else {
        if (!pulsacionLargaEjecutada) {
          if (modoCalibracion) {
            tablaVoltajes[litroCalibrando] = voltajeFiltrado;
            litroCalibrando++;

            if (litroCalibrando > MAX_LITROS) {
              guardarTablaEEPROM();
              modoCalibracion = false;
              referenciaInicializada = false;
              consumo = 0.0;
            }
          } else {
            primeraLectura = true;
            referenciaInicializada = false;
            consumo = 0.0;
          }
        }
      }
    }

    if (estadoConfirmado == LOW && !pulsacionLargaEjecutada) {
      unsigned long duracion = tiempoActual - tiempoInicioPulsacion;

      if (!modoCalibracion && duracion >= 3000) {
        pulsacionLargaEjecutada = true;
        modoCalibracion = true;
        litroCalibrando = 0;
        primeraLectura = true;
      } else if (modoCalibracion && duracion >= 2000) {
        pulsacionLargaEjecutada = true;
        guardarTablaEEPROM();
        modoCalibracion = false;
        referenciaInicializada = false;
        consumo = 0.0;
      }
    }
  }

  estadoBotonAnterior = lectura;
}

void actualizarPantallaCalibracion() {
  display.clearDisplay();
  display.setTextColor(BLACK);

  display.fillRect(0, 0, 84, 11, BLACK);
  display.setTextColor(WHITE);
  display.setTextSize(1);
  display.setCursor(6, 2);
  display.print("CALIBRAR DEP.");

  display.setTextColor(BLACK);
  display.setCursor(0, 15);
  display.print("Litro: ");
  display.setTextSize(2);
  display.setCursor(42, 13);
  display.print(litroCalibrando);

  display.setTextSize(1);
  display.setCursor(0, 31);
  display.print("V.act: ");
  display.print(voltajeFiltrado, 2);
  display.print("V");

  display.setCursor(0, 40);
  display.print("Click:OK 2s:Fin");

  display.display();
}

void calcularConsumoPorHora(unsigned long deltaTiempoMs) {
  float diferenciaLitros = litrosReferencia - litros;
  litrosReferencia = litros;

  if (diferenciaLitros <= 0.005) {
    consumo = consumo * (1.0 - FACTOR_FILTRO_CONSUMO);
    if (consumo < 0.1) consumo = 0.0;
    return;
  }

  float horasTranscurridas = deltaTiempoMs / 3600000.0;
  float consumoInstantaneo = diferenciaLitros / horasTranscurridas;

  if (consumo == 0.0) {
    consumo = consumoInstantaneo;
  } else {
    consumo = (FACTOR_FILTRO_CONSUMO * consumoInstantaneo) + ((1.0 - FACTOR_FILTRO_CONSUMO) * consumo);
  }
}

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

  // Respaldo por si hay un escalón invertido puntual en la tabla (ej. 4.25 -> 4.22)
  int indiceMasCercano = 0;
  float menorDiferencia = abs(v - tablaVoltajes[0]);
  for (int i = 1; i <= MAX_LITROS; i++) {
    float dif = abs(v - tablaVoltajes[i]);
    if (dif < menorDiferencia) {
      menorDiferencia = dif;
      indiceMasCercano = i;
    }
  }
  return (float)indiceMasCercano;
}

void actualizarPantalla() {
  display.clearDisplay();
  display.setTextColor(BLACK);

  // 1. MITAD IZQUIERDA -> CONSUMO Y AUTONOMÍA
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

  // 2. MITAD DERECHA -> BARRA DE NIVEL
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

  // 3. TEXTO CENTRADO DENTRO DE LA BARRA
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
