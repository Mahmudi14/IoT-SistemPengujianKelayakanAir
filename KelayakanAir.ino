
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <ArduinoJson.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <DHT.h>
#include <math.h>
#include <time.h>

#define BOT_TOKEN "9128992763:AAGbmAuULuttu2xEzgWOgVT0jmZtk86ObKI"

constexpr uint8_t PIN_TOMBOL = 27;
constexpr uint8_t PIN_PH = 35;
constexpr uint8_t PIN_KEKERUHAN = 34;
constexpr uint8_t PIN_DHT22 = 25;
constexpr uint8_t PIN_DS18B20 = 23;

constexpr float FAKTOR_PEMBAGI_KERUH = 2.5f;
constexpr float BASELINE_KERUH_V = 3.102575f;
constexpr float SENSITIVITAS_NTU = 0.0008f;
constexpr float BATAS_NTU = 3.0f;
constexpr float BATAS_SD_SEN0189 = 0.075f;
constexpr float BATAS_DRIFT_SEN0189 = 0.120f;
constexpr float MAKS_NTU_MODEL = 1011.93f;
constexpr float TOL_RENTANG_SUHU = 0.20f;
constexpr float TOL_RENTANG_DHT22 = 0.50f;
constexpr float TOL_RENTANG_PH = 0.12f;
constexpr float TOL_RENTANG_PH_MENTAH = 0.30f;

LiquidCrystal_I2C lcd(0x27, 16, 2);
OneWire oneWire(PIN_DS18B20);
DallasTemperature sensorSuhu(&oneWire);
DHT sensorUdara(PIN_DHT22, DHT22);
WiFiClientSecure telegramClient;
UniversalTelegramBot bot(BOT_TOKEN, telegramClient);

enum State {
  STANDBY,
  SIAP_SUHU,
  TUNGGU_SUHU,
  BACA_SUHU,
  GAGAL_SUHU,
  HASIL_SUHU,
  SIAP_AIR,
  TUNGGU_AIR,
  BACA_AIR,
  GAGAL_AIR,
  HASIL_AIR,
  SEDANG_KIRIM,
  GAGAL_KIRIM,
  BERHASIL_KIRIM
};

State state = STANDBY;

unsigned long waktuMasukState = 0;
unsigned long terakhirSampling = 0;
uint8_t penghitungStabil = 0;

float suhuUdara = NAN;
float kelembapanUdara = NAN;
float suhuAir = NAN;
float nilaiPH = NAN;
float nilaiKekeruhan = NAN;
float teganganKekeruhan = NAN;
float teganganADCph = NAN;
float teganganSensorPH = NAN;

bool statusLayak = false;

float suhuTerbaru = NAN;
float phTerbaru = NAN;
float phMentahTerbaru = NAN;
float phFilter = NAN;

bool suhuBaru = false;
bool phBaru = false;

float keruhTerbaru = NAN;
bool keruhSiap = false;

float sdKekeruhan = NAN;
float driftKekeruhan = NAN;

struct JendelaSepuluh {
  float data[10] = { 0 };
  uint8_t jumlah = 0;
  uint8_t indeks = 0;

  void reset() {
    jumlah = 0;
    indeks = 0;
  }

  void tambah(float nilai) {
    if (!isfinite(nilai)) return;
    data[indeks] = nilai;
    indeks = (indeks + 1) % 10;
    if (jumlah < 10) jumlah++;
  }

  bool penuh() const {
    return jumlah == 10;
  }

  float rataRata() const {
    if (jumlah == 0) return NAN;
    float total = 0.0f;
    for (uint8_t i = 0; i < jumlah; i++) {
      total += data[i];
    }
    return total / jumlah;
  }

  float rentang() const {
    if (!penuh()) return INFINITY;
    float kecil = data[0];
    float besar = data[0];

    for (uint8_t i = 1; i < 10; i++) {
      if (data[i] < kecil) kecil = data[i];
      if (data[i] > besar) besar = data[i];
    }
    return besar - kecil;
  }
};

JendelaSepuluh dataSuhu;
JendelaSepuluh dataPH;
JendelaSepuluh dataPHMentah;
JendelaSepuluh dataKelembapan;

uint32_t totalMilliVoltPH = 0;
uint8_t jumlahADC = 0;
unsigned long terakhirADC = 0;

uint16_t jumlahADCKeruh = 0;
unsigned long terakhirADCKeruh = 0;

double rataKeruh = 0;
double m2Keruh = 0;
double jumlahAwalKeruh = 0;
double jumlahAkhirKeruh = 0;

float kelompokKeruh[5] = { 0 };
double jumlahKelompokKeruh = 0;
bool adcKeruhGagal = false;

bool konversiSuhuBerjalan = false;
unsigned long waktuMulaiKonversi = 0;

unsigned long terakhirDHT22 = 0;
bool dhtPernahDibaca = false;
uint16_t dhtGagal = 0;

void tulisLCD(String baris1, String baris2);
void ubahState(State berikutnya);

void resetBacaPH() {
  totalMilliVoltPH = 0;
  jumlahADC = 0;
  terakhirADC = millis();
  teganganADCph = NAN;
  teganganSensorPH = NAN;
}

float bacaPH() {
  constexpr uint8_t JUMLAH_SAMPEL_ADC = 60;
  constexpr unsigned long JEDA_ADC_MS = 10UL;
  constexpr float V_PH4 = 2.990f;
  constexpr float V_PH7 = 2.575f;
  constexpr float V_PH9 = 2.223f;
  constexpr float FAKTOR_PEMBAGI = 2.5f;

  unsigned long sekarang = millis();

  if (sekarang - terakhirADC < JEDA_ADC_MS) {
    return NAN;
  }

  terakhirADC = sekarang;

  totalMilliVoltPH += analogReadMilliVolts(PIN_PH);
  jumlahADC++;

  if (jumlahADC < JUMLAH_SAMPEL_ADC) {
    return NAN;
  }

  float teganganGPIO =
    (totalMilliVoltPH / float(JUMLAH_SAMPEL_ADC)) / 1000.0f;

  float teganganPH =
    teganganGPIO * FAKTOR_PEMBAGI;

  totalMilliVoltPH = 0;
  jumlahADC = 0;

  teganganADCph = teganganGPIO;
  teganganSensorPH = teganganPH;

  if (teganganGPIO < 0.10f || teganganGPIO > 3.05f) {
    Serial.printf(
      "[PH] Tegangan tidak valid: %.4f V\n",
      teganganGPIO);
    return NAN;
  }

  float ph;

  if (teganganPH >= V_PH7) {
    ph = 6.86f + (teganganPH - V_PH7) * (4.01f - 6.86f) / (V_PH4 - V_PH7);
  } else {
    ph = 6.86f + (teganganPH - V_PH7) * (9.18f - 6.86f) / (V_PH9 - V_PH7);
  }

  return constrain(ph, 0.0f, 14.0f);
}

void resetBacaSuhu() {
  konversiSuhuBerjalan = false;
  waktuMulaiKonversi = 0;
}

float bacaSuhu() {
  constexpr unsigned long KONVERSI_SUHU_MS = 800UL;

  unsigned long sekarang = millis();

  if (!konversiSuhuBerjalan) {
    sensorSuhu.requestTemperatures();
    waktuMulaiKonversi = sekarang;
    konversiSuhuBerjalan = true;
    return NAN;
  }

  if (sekarang - waktuMulaiKonversi < KONVERSI_SUHU_MS) {
    return NAN;
  }

  konversiSuhuBerjalan = false;

  float hasil =
    sensorSuhu.getTempCByIndex(0);

  if (hasil == DEVICE_DISCONNECTED_C || !isfinite(hasil) || hasil < -55.0f || hasil > 125.0f || hasil == 85.0f) {

    Serial.println(
      "[DS18B20] Pembacaan gagal / sensor terputus.");

    return NAN;
  }

  return hasil;
}

void resetBacaDHT22() {
  terakhirDHT22 = 0;
  dhtPernahDibaca = false;
  dhtGagal = 0;
  dataKelembapan.reset();
  kelembapanUdara = NAN;
}

float bacaSuhuUdara() {
  constexpr unsigned long INTERVAL_DHT22_MS = 2200UL;

  unsigned long sekarang = millis();

  if (dhtPernahDibaca && sekarang - terakhirDHT22 < INTERVAL_DHT22_MS) {
    return NAN;
  }

  dhtPernahDibaca = true;
  terakhirDHT22 = sekarang;

  float t = sensorUdara.readTemperature();
  float h = sensorUdara.readHumidity();

  if (!isfinite(t) || !isfinite(h) || t < -40.0f || t > 80.0f || h < 0 || h > 100) {

    dhtGagal++;

    Serial.printf(
      "[DHT22] Gagal baca #%u. Periksa GPIO25, resistor 4.7k dan daya 3.3V.\n",
      dhtGagal);

    return NAN;
  }

  dataKelembapan.tambah(h);

  Serial.printf(
    "[DHT22] Suhu udara %.2f C | kelembapan %.1f %% | data suhu %u/10\n",
    t,
    h,
    (unsigned)(dataSuhu.jumlah < 10
                 ? dataSuhu.jumlah + 1
                 : 10));

  return t;
}

void resetBacaKekeruhan() {
  jumlahADCKeruh = 0;
  terakhirADCKeruh = millis();

  rataKeruh = 0;
  m2Keruh = 0;

  jumlahAwalKeruh = 0;
  jumlahAkhirKeruh = 0;
  jumlahKelompokKeruh = 0;

  for (uint8_t i = 0; i < 5; i++) {
    kelompokKeruh[i] = 0;
  }

  adcKeruhGagal = false;

  keruhTerbaru = NAN;
  keruhSiap = false;

  teganganKekeruhan = NAN;
  sdKekeruhan = NAN;
  driftKekeruhan = NAN;
}

float bacaKekeruhan() {
  constexpr uint16_t JUMLAH_SAMPEL = 150;
  constexpr unsigned long JEDA_ADC_MS = 100UL;

  if (keruhSiap) {
    return keruhTerbaru;
  }

  unsigned long sekarang = millis();

  if (sekarang - terakhirADCKeruh < JEDA_ADC_MS) {
    return NAN;
  }

  terakhirADCKeruh = sekarang;

  uint32_t milliVolt =
    analogReadMilliVolts(PIN_KEKERUHAN);

  if (milliVolt < 50 || milliVolt > 2000) {
    adcKeruhGagal = true;
  }

  float vSensor =
    milliVolt * 0.001f * FAKTOR_PEMBAGI_KERUH;

  jumlahADCKeruh++;

  double deviasi =
    vSensor - rataKeruh;

  rataKeruh +=
    deviasi / jumlahADCKeruh;

  m2Keruh +=
    deviasi * (vSensor - rataKeruh);

  if (jumlahADCKeruh <= 50) {
    jumlahAwalKeruh += vSensor;
  }

  if (jumlahADCKeruh > 100) {
    jumlahAkhirKeruh += vSensor;
  }

  jumlahKelompokKeruh += vSensor;

  if (jumlahADCKeruh % 30 == 0) {
    uint8_t indeks =
      jumlahADCKeruh / 30 - 1;

    kelompokKeruh[indeks] =
      jumlahKelompokKeruh / 30.0f;

    jumlahKelompokKeruh = 0;

    Serial.printf(
      "[SEN0189] %u/150 | rata-rata sementara %.4f V | kelompok %u %.4f V\n",
      (unsigned)jumlahADCKeruh,
      (float)rataKeruh,
      (unsigned)(indeks + 1),
      kelompokKeruh[indeks]);
  }

  if (jumlahADCKeruh < JUMLAH_SAMPEL) {
    return NAN;
  }

  float kelompokUrut[5];

  for (uint8_t i = 0; i < 5; i++) {
    kelompokUrut[i] = kelompokKeruh[i];
  }

  for (uint8_t i = 1; i < 5; i++) {
    float kunci = kelompokUrut[i];
    int8_t j = i - 1;

    while (j >= 0 && kelompokUrut[j] > kunci) {
      kelompokUrut[j + 1] =
        kelompokUrut[j];
      j--;
    }

    kelompokUrut[j + 1] = kunci;
  }

  teganganKekeruhan =
    kelompokUrut[2];

  sdKekeruhan = sqrt(
    m2Keruh / (JUMLAH_SAMPEL - 1));

  driftKekeruhan = fabs(
    jumlahAkhirKeruh / 50.0 - jumlahAwalKeruh / 50.0);

  keruhSiap = true;

  float selisihV =
    BASELINE_KERUH_V - teganganKekeruhan;

  Serial.printf(
    "[SEN0189] ADC %.4f V | sensor %.4f V | baseline %.4f V | delta %.4f V\n",
    teganganKekeruhan / FAKTOR_PEMBAGI_KERUH,
    teganganKekeruhan,
    BASELINE_KERUH_V,
    selisihV);

  Serial.printf(
    "[SEN0189] SD %.5f V (batas %.3f) | drift %.5f V (batas %.3f)\n",
    sdKekeruhan,
    BATAS_SD_SEN0189,
    driftKekeruhan,
    BATAS_DRIFT_SEN0189);

  if (adcKeruhGagal || !isfinite(teganganKekeruhan) || !isfinite(sdKekeruhan) || !isfinite(driftKekeruhan) || sdKekeruhan > BATAS_SD_SEN0189 || driftKekeruhan > BATAS_DRIFT_SEN0189) {

    Serial.println(
      "[SEN0189] GAGAL: ADC, noise, atau drift tidak valid.");

    return NAN;
  }

  if (selisihV < 0) {
    selisihV = 0;
  }

  keruhTerbaru =
    selisihV / SENSITIVITAS_NTU;

  if (!isfinite(keruhTerbaru) || keruhTerbaru > MAKS_NTU_MODEL) {

    keruhTerbaru = NAN;

    Serial.println(
      "[SEN0189] GAGAL: hasil di luar model NTU.");

    return NAN;
  }

  Serial.printf(
    "[SEN0189] SELESAI | kekeruhan ~%.1f NTU estimasi\n",
    keruhTerbaru);

  return keruhTerbaru;
}

bool cekKestabilan(
  const JendelaSepuluh& jendela,
  float toleransi) {
  return jendela.penuh() && jendela.rentang() <= toleransi;
}

bool tentukanKelayakan(
  float ph,
  float tAir,
  float tUdara,
  float ntu) {
  if (!isfinite(ph) || !isfinite(tAir) || !isfinite(tUdara) || !isfinite(ntu)) {
    return false;
  }

  bool phSesuai =
    ph >= 6.5f && ph <= 8.5f;

  bool suhuSesuai =
    fabsf(tAir - tUdara) <= 3.0f;

  bool keruhSesuai =
    ntu >= 0.0f && ntu < BATAS_NTU;

  Serial.printf(
    "[EVALUASI] pH %s | selisih suhu %.2f C %s | keruh %.1f NTU %s\n",
    phSesuai ? "OK" : "TIDAK",
    fabsf(tAir - tUdara),
    suhuSesuai ? "OK" : "TIDAK",
    ntu,
    keruhSesuai ? "OK" : "TIDAK");

  return phSesuai && suhuSesuai && keruhSesuai;
}

void resetSesi() {
  suhuUdara = NAN;
  kelembapanUdara = NAN;
  suhuAir = NAN;
  nilaiPH = NAN;
  nilaiKekeruhan = NAN;

  statusLayak = false;

  resetBacaKekeruhan();
  resetBacaDHT22();

  dataSuhu.reset();
  dataPH.reset();
  dataPHMentah.reset();

  suhuTerbaru = NAN;
  phTerbaru = NAN;
  phMentahTerbaru = NAN;
  phFilter = NAN;

  suhuBaru = false;
  phBaru = false;

  penghitungStabil = 0;

  resetBacaSuhu();
  resetBacaPH();
}

void ubahState(State berikutnya) {
  state = berikutnya;
  waktuMasukState = millis();

  Serial.printf(
    "\n[STATE] Berubah ke: %d\n",
    (int)state);

  if (berikutnya == STANDBY) {
    resetSesi();
  }

  if (berikutnya == BACA_SUHU || berikutnya == BACA_AIR) {

    dataSuhu.reset();
    dataPH.reset();
    dataPHMentah.reset();

    suhuTerbaru = NAN;
    phTerbaru = NAN;
    phMentahTerbaru = NAN;
    phFilter = NAN;

    suhuBaru = false;
    phBaru = false;

    penghitungStabil = 0;
    terakhirSampling = millis();

    resetBacaSuhu();
    resetBacaPH();

    if (berikutnya == BACA_SUHU) {
      resetBacaDHT22();
    }

    if (berikutnya == BACA_AIR) {
      resetBacaKekeruhan();
    }

    Serial.println(
      "[SISTEM] Stabilisasi 30 detik selesai. Pembacaan dimulai.");
  }

  if (berikutnya == SEDANG_KIRIM) {
    tulisLCD(
      "MENGIRIM DATA...",
      "KE TELEGRAM");
  }
}

void diagnostikGagal() {
  Serial.println(
    "===== DIAGNOSTIK GAGAL =====");

  if (state == BACA_SUHU) {

    Serial.printf(
      "DHT22 suhu udara: %u/10 | rentang %.3f C | batas %.2f C\n",
      dataSuhu.jumlah,
      dataSuhu.rentang(),
      TOL_RENTANG_DHT22);

    Serial.printf(
      "DHT22 kelembapan: %.1f %% | pembacaan gagal: %u\n",
      dataKelembapan.rataRata(),
      dhtGagal);

  } else {

    Serial.printf(
      "DS18B20 suhu air: %u/10 | rentang %.3f C | batas %.2f C\n",
      dataSuhu.jumlah,
      dataSuhu.rentang(),
      TOL_RENTANG_SUHU);

    Serial.printf(
      "PH4502C: %u/10 | rentang filter %.3f | rentang mentah %.3f\n",
      dataPH.jumlah,
      dataPH.rentang(),
      dataPHMentah.rentang());

    Serial.printf(
      "SEN0189: %u/150 | siap %s | tegangan %.4f V | SD %.5f | drift %.5f\n",
      (unsigned)jumlahADCKeruh,
      keruhSiap ? "YA" : "TIDAK",
      teganganKekeruhan,
      sdKekeruhan,
      driftKekeruhan);
  }

  Serial.println("============================");
}

void prosesPengukuran() {
  constexpr unsigned long
    STABILISASI_AWAL_MS = 30000UL;

  constexpr unsigned long
    BATAS_BACA_MS = 60000UL;

  constexpr unsigned long
    INTERVAL_DATA_MS = 1000UL;

  constexpr uint8_t
    STABIL_BERTURUT = 3;

  unsigned long sekarang = millis();

  if (state == TUNGGU_SUHU || state == TUNGGU_AIR) {

    if (sekarang - waktuMasukState >= STABILISASI_AWAL_MS) {

      ubahState(
        state == TUNGGU_SUHU
          ? BACA_SUHU
          : BACA_AIR);
    }

    return;
  }

  if (state != BACA_SUHU && state != BACA_AIR) {
    return;
  }

  if (sekarang - waktuMasukState >= BATAS_BACA_MS) {

    diagnostikGagal();

    ubahState(
      state == BACA_SUHU
        ? GAGAL_SUHU
        : GAGAL_AIR);

    return;
  }

  if (state == BACA_SUHU) {

    float udara = bacaSuhuUdara();

    if (!isfinite(udara)) {
      return;
    }

    dataSuhu.tambah(udara);

    bool stabil = cekKestabilan(
      dataSuhu,
      TOL_RENTANG_DHT22);

    penghitungStabil =
      stabil ? penghitungStabil + 1 : 0;

    Serial.printf(
      "[DHT22] jendela %u/10 | rentang %.3f C | stabil berturut %u/3\n",
      dataSuhu.jumlah,
      dataSuhu.rentang(),
      penghitungStabil);

    if (penghitungStabil < STABIL_BERTURUT) {
      return;
    }

    suhuUdara = dataSuhu.rataRata();

    kelembapanUdara =
      dataKelembapan.rataRata();

    Serial.printf(
      "[DHT22] TERKUNCI | suhu udara %.2f C | kelembapan %.1f %%\n",
      suhuUdara,
      kelembapanUdara);

    ubahState(HASIL_SUHU);

    return;
  }

  float suhu = bacaSuhu();

  if (isfinite(suhu)) {
    suhuTerbaru = suhu;
    suhuBaru = true;
  }

  float ph = bacaPH();

  if (isfinite(ph)) {

    phMentahTerbaru = ph;

    phFilter =
      isfinite(phFilter)
        ? (0.25f * ph + 0.75f * phFilter)
        : ph;

    phTerbaru = phFilter;
    phBaru = true;
  }

  if (!keruhSiap) {
    bacaKekeruhan();
  }

  if (keruhSiap && !isfinite(keruhTerbaru)) {

    Serial.println(
      "[SISTEM] Pengukuran air gagal karena SEN0189 tidak valid.");

    diagnostikGagal();
    ubahState(GAGAL_AIR);

    return;
  }

  if (sekarang - terakhirSampling < INTERVAL_DATA_MS) {
    return;
  }

  terakhirSampling = sekarang;

  bool dataLengkap =
    suhuBaru && phBaru;

  if (dataLengkap) {

    dataSuhu.tambah(suhuTerbaru);
    dataPH.tambah(phTerbaru);
    dataPHMentah.tambah(phMentahTerbaru);

    Serial.printf(
      "[AIR %lus] DS18B20 %.2f C | pH mentah %.3f, filter %.3f | ADC pH %.4f V | pH probe %.4f V\n",
      (unsigned long)((sekarang - waktuMasukState) / 1000),
      suhuTerbaru,
      phMentahTerbaru,
      phTerbaru,
      teganganADCph,
      teganganSensorPH);

  } else {

    dataSuhu.reset();
    dataPH.reset();
    dataPHMentah.reset();

    penghitungStabil = 0;

    Serial.printf(
      "[AIR] Data baru belum lengkap: suhu %s | pH %s\n",
      suhuBaru ? "YA" : "TIDAK",
      phBaru ? "YA" : "TIDAK");
  }

  suhuBaru = false;
  phBaru = false;

  bool suhuStabil = cekKestabilan(
    dataSuhu,
    TOL_RENTANG_SUHU);

  bool phStabil =
    cekKestabilan(
      dataPH,
      TOL_RENTANG_PH)
    && cekKestabilan(
      dataPHMentah,
      TOL_RENTANG_PH_MENTAH);

  bool keruhStabil =
    keruhSiap && isfinite(keruhTerbaru);

  penghitungStabil =
    (suhuStabil && phStabil && keruhStabil)
      ? penghitungStabil + 1
      : 0;

  Serial.printf(
    "[STABIL] suhu %s (%.3f C), pH %s (%.3f/%.3f), SEN0189 %s (%u/150), konfirmasi %u/3\n",
    suhuStabil ? "OK" : "BELUM",
    dataSuhu.rentang(),
    phStabil ? "OK" : "BELUM",
    dataPH.rentang(),
    dataPHMentah.rentang(),
    keruhStabil ? "OK" : "BELUM",
    (unsigned)jumlahADCKeruh,
    penghitungStabil);

  if (penghitungStabil < STABIL_BERTURUT) {
    return;
  }

  suhuAir = dataSuhu.rataRata();
  nilaiPH = dataPH.rataRata();
  nilaiKekeruhan = keruhTerbaru;

  statusLayak = tentukanKelayakan(
    nilaiPH,
    suhuAir,
    suhuUdara,
    nilaiKekeruhan);

  Serial.println(
    "\n============================");

  Serial.println(
    "HASIL PENGUKURAN AIR");

  Serial.println(
    "============================");

  Serial.printf(
    "DHT22 suhu udara   : %.2f C\n",
    suhuUdara);

  Serial.printf(
    "DHT22 kelembapan   : %.1f %%\n",
    kelembapanUdara);

  Serial.printf(
    "DS18B20 suhu air   : %.2f C\n",
    suhuAir);

  Serial.printf(
    "Selisih suhu       : %.2f C\n",
    fabsf(suhuAir - suhuUdara));

  Serial.printf(
    "PH4502C pH         : %.2f\n",
    nilaiPH);

  Serial.printf(
    "PH4502C ADC        : %.4f V\n",
    teganganADCph);

  Serial.printf(
    "PH4502C tegangan   : %.4f V\n",
    teganganSensorPH);

  Serial.printf(
    "SEN0189 ADC        : %.4f V\n",
    teganganKekeruhan / FAKTOR_PEMBAGI_KERUH);

  Serial.printf(
    "SEN0189 tegangan   : %.4f V\n",
    teganganKekeruhan);

  Serial.printf(
    "SEN0189 baseline   : %.4f V\n",
    BASELINE_KERUH_V);

  Serial.printf(
    "SEN0189 selisih    : %.4f V\n",
    BASELINE_KERUH_V - teganganKekeruhan);

  Serial.printf(
    "SEN0189 SD         : %.5f V\n",
    sdKekeruhan);

  Serial.printf(
    "SEN0189 drift      : %.5f V\n",
    driftKekeruhan);

  Serial.printf(
    "Kekeruhan estimasi : %.1f NTU\n",
    nilaiKekeruhan);

  Serial.printf(
    "STATUS             : %s\n",
    statusLayak
      ? "LAYAK"
      : "TIDAK LAYAK");

  Serial.println(
    "============================\n");

  ubahState(HASIL_AIR);
}

void tekanSingkat() {
  switch (state) {

    case STANDBY:
      ubahState(SIAP_SUHU);
      break;

    case SIAP_SUHU:
      ubahState(TUNGGU_SUHU);
      break;

    case GAGAL_SUHU:
      ubahState(TUNGGU_SUHU);
      break;

    case HASIL_SUHU:
      ubahState(SIAP_AIR);
      break;

    case SIAP_AIR:
      ubahState(TUNGGU_AIR);
      break;

    case GAGAL_AIR:
      ubahState(TUNGGU_AIR);
      break;

    case HASIL_AIR:
      ubahState(SEDANG_KIRIM);
      break;

    case GAGAL_KIRIM:
      ubahState(SEDANG_KIRIM);
      break;

    case BERHASIL_KIRIM:
      ubahState(STANDBY);
      break;

    default:
      break;
  }
}

void tekanPanjang() {
  if (state != STANDBY) {
    Serial.println(
      "[TOMBOL] Sesi dibatalkan, kembali ke MONITORING AIR.");

    ubahState(STANDBY);
  }
}

void prosesTombol() {
  constexpr unsigned long DEBOUNCE_MS = 40UL;
  constexpr unsigned long TEKAN_LAMA_MS = 3000UL;

  static bool sebelumnyaRaw = HIGH;
  static bool tombolStabil = HIGH;
  static bool sudahPanjang = false;

  static unsigned long perubahanRaw = 0;
  static unsigned long awalTekan = 0;

  unsigned long sekarang = millis();
  bool raw = digitalRead(PIN_TOMBOL);

  if (raw != sebelumnyaRaw) {
    perubahanRaw = sekarang;
    sebelumnyaRaw = raw;
  }

  if (sekarang - perubahanRaw >= DEBOUNCE_MS && raw != tombolStabil) {

    tombolStabil = raw;

    if (tombolStabil == LOW) {
      awalTekan = sekarang;
      sudahPanjang = false;
    } else if (!sudahPanjang) {
      tekanSingkat();
    }
  }

  if (tombolStabil == LOW && !sudahPanjang && sekarang - awalTekan >= TEKAN_LAMA_MS) {

    sudahPanjang = true;
    tekanPanjang();
  }
}

void tulisLCD(
  String baris1,
  String baris2) {
  auto rataTengah = [](String teks) -> String {
    teks = teks.substring(0, 16);

    uint8_t spasiKiri =
      (16 - teks.length()) / 2;

    String hasil;
    hasil.reserve(16);

    for (uint8_t i = 0; i < spasiKiri; i++) {
      hasil += ' ';
    }

    hasil += teks;

    while (hasil.length() < 16) {
      hasil += ' ';
    }

    return hasil;
  };

  static String barisLama1 = "";
  static String barisLama2 = "";

  String teks1 = rataTengah(baris1);
  String teks2 = rataTengah(baris2);

  if (teks1 != barisLama1) {
    lcd.setCursor(0, 0);
    lcd.print(teks1);
    barisLama1 = teks1;
  }

  if (teks2 != barisLama2) {
    lcd.setCursor(0, 1);
    lcd.print(teks2);
    barisLama2 = teks2;
  }
}

void tampilkanLCD() {
  constexpr unsigned long LCD_UPDATE_MS = 180UL;
  constexpr unsigned long LAMA_HASIL_MS = 7000UL;
  constexpr unsigned long LAMA_PETUNJUK_MS = 2000UL;

  static unsigned long terakhirTampil = 0;

  unsigned long sekarang = millis();

  if (sekarang - terakhirTampil < LCD_UPDATE_MS) {
    return;
  }

  terakhirTampil = sekarang;

  switch (state) {

    case STANDBY:
      tulisLCD("MONITORING AIR", "");
      break;

    case SIAP_SUHU:
      tulisLCD("SIAP BACA", "SUHU UDARA");
      break;

    case TUNGGU_SUHU:
    case BACA_SUHU:
      {

        uint8_t titik =
          1 + ((sekarang / 450UL) % 3);

        String animasi = "SUHU UDARA";

        for (uint8_t i = 0; i < titik; i++) {
          animasi += '.';
        }

        tulisLCD(
          "SEDANG MEMBACA",
          animasi);

        break;
      }

    case GAGAL_SUHU:
      tulisLCD(
        "SUHU TDK STABIL",
        "BACA ULANG?");
      break;

    case HASIL_SUHU:
      tulisLCD(
        "SUHU UDARA",
        String(suhuUdara, 2) + " C");
      break;

    case SIAP_AIR:
      tulisLCD("SIAP BACA AIR", "");
      break;

    case TUNGGU_AIR:
    case BACA_AIR:
      {

        uint8_t titik =
          1 + ((sekarang / 450UL) % 3);

        String animasi = "AIR";

        for (uint8_t i = 0; i < titik; i++) {
          animasi += '.';
        }

        tulisLCD(
          "PROSES MEMBACA",
          animasi);

        break;
      }

    case GAGAL_AIR:
      tulisLCD(
        "DATA TDK STABIL",
        "BACA ULANG?");
      break;

    case HASIL_AIR:
      {

        unsigned long waktuHalaman =
          (sekarang - waktuMasukState) % (LAMA_HASIL_MS + LAMA_PETUNJUK_MS);

        if (waktuHalaman < LAMA_HASIL_MS) {

          String barisNilai =
            String(nilaiPH, 2) + "; " + String(suhuAir, 1) + "; " + String(nilaiKekeruhan, 1);

          tulisLCD(
            barisNilai,
            statusLayak
              ? "LAYAK"
              : "TIDAK LAYAK");

        } else {
          tulisLCD(
            "HASIL TERSIMPAN",
            "TEKAN UTK KIRIM");
        }

        break;
      }

    case SEDANG_KIRIM:
      tulisLCD(
        "MENGIRIM DATA...",
        "KE TELEGRAM");
      break;

    case GAGAL_KIRIM:
      tulisLCD(
        "KIRIM GAGAL",
        "KIRIM ULANG?");
      break;

    case BERHASIL_KIRIM:
      tulisLCD(
        "KIRIM DATA",
        "BERHASIL");
      break;
  }
}

void konfigurasiWiFi() {
  const char* WIFI_SSID = "Ok";
  const char* WIFI_PASSWORD = "11112222";

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  WiFi.begin(
    WIFI_SSID,
    WIFI_PASSWORD);

  configTime(
    0,
    0,
    "pool.ntp.org",
    "time.google.com");
}

bool kirimData() {
  const char* CHAT_ID = "5596181249";

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(
      "[TELEGRAM] Gagal: Wi-Fi tidak terhubung.");

    WiFi.reconnect();
    return false;
  }

  if (time(nullptr) < 1700000000) {
    Serial.println(
      "[TELEGRAM] Gagal: waktu internet belum sinkron.");

    return false;
  }

  String pesan;
  pesan.reserve(250);

  pesan += "MONITORING KELAYAKAN AIR\n\n";

  pesan +=
    "Suhu udara: " + String(suhuUdara, 2) + " C\n";

  pesan +=
    "Suhu air: " + String(suhuAir, 2) + " C\n";

  pesan +=
    "pH: " + String(nilaiPH, 2) + "\n";

  pesan +=
    "Kekeruhan: " + String(nilaiKekeruhan, 1) + " NTU\n\n";

  pesan += "STATUS : ";

  pesan += statusLayak
             ? "LAYAK"
             : "TIDAK LAYAK";

  Serial.printf(
    "[WIFI] IP: %s | RSSI: %d dBm\n",
    WiFi.localIP().toString().c_str(),
    WiFi.RSSI());

  Serial.println(
    "[TELEGRAM] Mengirim data...");

  bool sukses = bot.sendMessage(
    CHAT_ID,
    pesan,
    "");

  Serial.println(
    sukses
      ? "[TELEGRAM] Berhasil."
      : "[TELEGRAM] Gagal.");

  if (!sukses) {

    bool apiTerhubung = bot.getMe();

    Serial.println(
      apiTerhubung
        ? "[TELEGRAM] API OK; periksa Chat ID."
        : "[TELEGRAM] API gagal; periksa token/TLS.");
  }

  return sukses;
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_TOMBOL, INPUT_PULLUP);

  Wire.begin(21, 22);

  lcd.init();
  lcd.backlight();
  lcd.clear();

  tulisLCD("MONITORING AIR", "");

  sensorUdara.begin();

  sensorSuhu.begin();
  sensorSuhu.setResolution(12);
  sensorSuhu.setWaitForConversion(false);

  analogReadResolution(12);

  analogSetPinAttenuation(
    PIN_PH,
    ADC_11db);

  analogSetPinAttenuation(
    PIN_KEKERUHAN,
    ADC_11db);

  telegramClient.setCACert(
    TELEGRAM_CERTIFICATE_ROOT);

  telegramClient.setTimeout(12000);

  konfigurasiWiFi();

  resetSesi();

  waktuMasukState = millis();

  Serial.println(
    "========================================");

  Serial.println(
    "MONITORING AIR - DHT22 + DS18B20 + PH + SEN0189");

  Serial.println(
    "========================================");

  Serial.println(
    "DHT22 suhu udara: GPIO25 | VCC 3V3 | pull-up 4.7k");

  Serial.printf(
    "DS18B20 suhu air: GPIO23 | jumlah %d\n",
    sensorSuhu.getDeviceCount());

  Serial.println(
    "PH-4502C: GPIO35 | ADC1");

  Serial.println(
    "SEN0189: GPIO34 | ADC1 | pembagi tegangan 2.5");

  Serial.println(
    "LCD: SDA GPIO21 | SCL GPIO22");

  Serial.println(
    "Tombol: GPIO27 | singkat lanjut | tahan 3 detik batal");

  Serial.printf(
    "Baseline tetap SEN0189: %.4f V\n",
    BASELINE_KERUH_V);

  Serial.println(
    "Stabilisasi 30 detik | waktu pengukuran maksimal 60 detik");

  Serial.println(
    "Tidak ada perintah Serial Monitor.");

  Serial.println(
    "========================================");
}

void loop() {
  prosesTombol();

  prosesPengukuran();

  tampilkanLCD();

  if (state == SEDANG_KIRIM) {

    bool sukses = kirimData();

    ubahState(
      sukses
        ? BERHASIL_KIRIM
        : GAGAL_KIRIM);
  }
}
