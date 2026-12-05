// Standalone test for the SRF05 / HY-SRF05 ultrasonic sensor.
// Wiring: VCC -> 5V, GND -> GND, OUT -> not connected.
// Swap these two if you wired it the other way round.
#define TRIG_PIN 4
#define ECHO_PIN 2

#define MEASURE_INTERVAL_MS 100
#define MAX_DISTANCE_MM 4000                // the SRF05 is rated to about 4 m
#define MICRO_SECONDS_PER_MM 5.83f          // sound out and back: 2 / 0.343 mm/us
#define ECHO_TIMEOUT_US ((unsigned long)(MAX_DISTANCE_MM * MICRO_SECONDS_PER_MM) + 1000)

// Serial Plotter always auto-scales. Printing two constant lines at these
// values keeps the y-axis fixed between them.
#define PLOT_Y_MIN_MM 0
#define PLOT_Y_MAX_MM 1000

void setup() {
  Serial.begin(9600);
  // The Leonardo's USB serial needs a moment after reset. Wait up to 3 s
  // for Serial Plotter/Monitor so the first samples aren't lost, then run anyway.
  while (!Serial && millis() < 3000) {}

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  // No startup text: Serial Plotter tries to plot every line it receives.
}

void loop() {
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long echoUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

  // Serial Plotter format: label:value pairs separated by commas, one line per sample.
  // No echo is plotted as 0 so it shows up as a drop to the bottom.
  float distanceMm = (echoUs == 0) ? 0 : echoUs / MICRO_SECONDS_PER_MM;
  Serial.print("min:");
  Serial.print(PLOT_Y_MIN_MM);
  Serial.print(",max:");
  Serial.print(PLOT_Y_MAX_MM);
  Serial.print(",distance_mm:");
  Serial.println(distanceMm, 0);

  delay(MEASURE_INTERVAL_MS);
}
