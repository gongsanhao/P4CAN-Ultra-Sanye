#pragma once
// A new controller session starts silent. Only a recent CHASSIS RX observation
// permits cached transmission. Record the first accepted enqueue separately.

#include <Arduino.h>

#define EAP_NR_NS             "features"
#define EAP_NR_KEY_ON         "eapNrOn"    // independent toggle (default true)
#define EAP_NR_KEY_FRAME      "eapFrame"   // cached 0x331 payload (2..16 hex chars)
#define EAP_NR_WINDOW_MS      15000u       // bounded 15 s burst (5 s 20 Hz + 10 s 10 Hz); never floods Park forever
#define EAP_NR_BOOT_BLIND_MS  10000u       // max pre-0x331 blind boot prime (12V sleep safe)
#define EAP_NR_FAST_WINDOW_MS 5000u
#define EAP_NR_FAST_PERIOD_MS 50u          // 20 Hz during first 5 s
#define EAP_NR_PERIOD_MS      100u         // 10 Hz during 5..15 s
#define EAP_NR_MAX_FRAME      650u
#define EAP_NR_STOCK_FRESH_MS 2500u
#define EAP_NR_MCU_REBOOT_GAP_MS 6000u
#define EAP_NR_WAKE_CONFIRM_NEED 2u        // need 2 extra stock 0x331 (3 total) after >=6 s gap

static volatile bool     eapNrEnabled = true;
static uint8_t           eapNrFrame[8] = {};
static volatile uint8_t  eapNrFrameLen = 0;
static volatile bool     eapNrFrameValid = false;
static volatile bool     eapNrPersisted = false;
static volatile bool     eapNrPersistPending = false;
static volatile bool     eapNrBootPrimeOk = false;
static volatile uint32_t eapNrStockRx = 0;
static volatile uint32_t eapNrStockMs = 0;
static volatile uint32_t eapNrReplayOk = 0;
static volatile uint32_t eapNrReplayFail = 0;
static volatile uint32_t eapNrReplayBusy = 0;
static volatile uint32_t eapNrReplaySkip = 0;
static volatile uint32_t eapNrLastReplayMs = 0;
static volatile uint32_t eapNrAttemptMs=0, eapNrConsumedRxMs=0;
static volatile bool eapNrAwaitStock=false;
static volatile bool eapNrWakeConfirmPending=false;
static volatile uint8_t eapNrWakeConfirmLeft=0;
static volatile bool eapNrCabinActive=false;
static volatile uint32_t eapNrCabinMs=0;
static volatile uint32_t eapNrUnoccupiedSinceMs=0;
static bool eapNrContinuousRx=false;
static volatile int16_t  eapNrLastErr = 0;
static volatile uint32_t eapNrArmedMs = 0;
static volatile uint16_t eapNrBurst = 0;

static void eapNrLoad() {
  Preferences p;
  if (!p.begin(EAP_NR_NS, true)) return;
  const bool on = p.getBool(EAP_NR_KEY_ON, true);
  const String hex = p.getString(EAP_NR_KEY_FRAME, "");
  p.end();
  portENTER_CRITICAL(&serviceSettingsMux);
  eapNrEnabled = on;
  portEXIT_CRITICAL(&serviceSettingsMux);
  const size_t hexLen = hex.length();
  if (hexLen < 2u || hexLen > 16u || (hexLen & 1u) != 0u) return;
  const uint8_t dlc = (uint8_t)(hexLen / 2u);
  auto nib = [](char c) -> int8_t {
    if (c >= '0' && c <= '9') return (int8_t)(c - '0');
    if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
    if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
    return -1;
  };
  uint8_t tmp[8] = {};
  for (uint8_t i = 0; i < dlc; i++) {
    const int8_t a = nib(hex[i * 2]), b = nib(hex[i * 2 + 1]);
    if (a < 0 || b < 0) return;
    tmp[i] = (uint8_t)((a << 4) | b);
  }
  for (uint8_t i = 0; i < dlc; i++) eapNrFrame[i] = tmp[i];
  eapNrFrameLen = dlc;
  eapNrFrameValid = true;
  eapNrPersisted = true;  // already on disk: do not rewrite this power cycle
}

static bool ultraFastBootSave();

static void eapNrPersistFrame() {
  uint8_t frameCopy[8] = {};
  uint8_t len = 0;
  bool valid = false;
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool alreadyPersisted = eapNrPersisted;
  valid = eapNrFrameValid;
  len = eapNrFrameLen;
  if (valid && len >= 1u && len <= 8u) memcpy(frameCopy, eapNrFrame, len);
  portEXIT_CRITICAL(&serviceSettingsMux);
  if (alreadyPersisted || !valid || len < 1u || len > 8u) return;
  char hex[17];
  for (uint8_t i = 0; i < len; i++)
    snprintf(hex + i * 2, 3, "%02X", frameCopy[i]);
  hex[len * 2] = '\0';
  Preferences p;
  if (!p.begin(EAP_NR_NS, false)) return;
  const size_t n = p.putString(EAP_NR_KEY_FRAME, hex);
  p.end();
  if (n > 0) {
    portENTER_CRITICAL(&serviceSettingsMux);
    // Only mark persisted if eapNrFrame did not change concurrently while writing NVS.
    if (eapNrFrameValid && eapNrFrameLen == len && memcmp(eapNrFrame, frameCopy, len) == 0) {
      eapNrPersisted = true;
      eapNrPersistPending = false;
    }
    portEXIT_CRITICAL(&serviceSettingsMux);
    (void)ultraFastBootSave();
  }
}

static void eapNrReapplyModeOnModeChange(uint8_t mode) {
  bool needPersist = false;
  portENTER_CRITICAL(&serviceSettingsMux);
  if (chinaRestoreLastRawValid && chinaRestoreLastDlc >= 1u && chinaRestoreLastDlc <= 8u) {
    memcpy(eapNrFrame, chinaRestoreLastRaw, chinaRestoreLastDlc);
    eapNrFrame[0] = chinaRestorePatchByte0(chinaRestoreLastRaw[0], mode);
    eapNrFrameLen = chinaRestoreLastDlc;
    eapNrFrameValid = true;
    eapNrPersisted = false;
    eapNrPersistPending = true;
    needPersist = true;
  } else if (eapNrFrameValid && eapNrFrameLen >= 1u && eapNrFrameLen <= 8u) {
    eapNrFrame[0] = chinaRestorePatchByte0(eapNrFrame[0], mode);
    eapNrPersisted = false;
    eapNrPersistPending = true;
    needPersist = true;
  }
  portEXIT_CRITICAL(&serviceSettingsMux);
  if (needPersist) eapNrPersistFrame();
}

static void eapNrServicePersistInLoop() {
  if (canMaintenanceActive()) return;
  if (eapNrPersistPending && !eapNrPersisted) {
    eapNrPersistFrame();
  }
}

static bool eapNrSetEnabled(bool on) {
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(100)) != pdTRUE)
    return false;
  Preferences p;
  bool saved = false;
  if (p.begin(EAP_NR_NS, false)) {
    saved = p.putBool(EAP_NR_KEY_ON, on) == sizeof(bool);
    p.end();
  }
  if (saved) {
    portENTER_CRITICAL(&serviceSettingsMux);
    eapNrEnabled = on;
    portEXIT_CRITICAL(&serviceSettingsMux);
    if (on) {
      if (eapNrFrameValid && !eapNrPersisted) eapNrPersistFrame();
      eapNrArmedMs = 0;
      eapNrBurst = 0;
      eapNrAttemptMs=0;
      eapNrLastReplayMs = 0;
      eapNrWakeConfirmPending = false;
      eapNrWakeConfirmLeft = 0;
    }
  }
  xSemaphoreGive(canTxBarrierMutex);
  if (saved) (void)ultraFastBootSave();
  return saved;
}

static esp_err_t eapNrTransmitChassisDirect(TickType_t txWait) {
  uint8_t frameCopy[8] = {};
  uint8_t len = 0;
  bool valid = false;
  portENTER_CRITICAL(&serviceSettingsMux);
  valid = eapNrFrameValid;
  len = eapNrFrameLen;
  if (valid && len >= 1u && len <= 8u) memcpy(frameCopy, eapNrFrame, len);
  portEXIT_CRITICAL(&serviceSettingsMux);
  if (!p4CanHandles[P4_CHASSIS] || !p4CanOnline[P4_CHASSIS] ||
      !valid || len < 1u || len > 8u) {
    return ESP_ERR_INVALID_STATE;
  }
  twai_message_t f = {};
  f.identifier = 0x331u;
  f.extd = 0;
  f.rtr = 0;
  f.data_length_code = len;
  for (uint8_t i = 0; i < len; i++) f.data[i] = frameCopy[i];
  const esp_err_t err = twai_transmit_v2(p4CanHandles[P4_CHASSIS], &f, txWait);
  if (err == ESP_OK) __atomic_add_fetch(&p4CanTxAccepted[P4_CHASSIS], 1U, __ATOMIC_RELAXED);
  else __atomic_add_fetch(&p4CanTxRejected[P4_CHASSIS], 1U, __ATOMIC_RELAXED);
  return err;
}

static int64_t eapNrStartUs=0;
static volatile uint32_t uBootPrimeUs=0;
static volatile bool uBootPrimeRecorded=false;

// Passive cabin-occupancy observer on 0x3A1 (VCFRONT_vehicleStatus, driver mux):
//   d[0] bit7 = VCFRONT_driverPresent, d[1] bit0 = VCFRONT_passengerPresent,
//   d[3] bit7 = VCFRONT_driverDoorStatus (1=CLOSED, 0=OPEN).
// Distinguishes an occupied/door-open parked vehicle (needs continuous P-gear
// 0x331 protection on 300.12, #19) from a locked unoccupied vehicle entering
// sleep on OBD constant power (strict 15 s cap, #13).
static void eapNrObserveCabin3a1(uint8_t bus, uint32_t id, uint8_t dlc,
                                 const uint8_t *data, uint32_t ms) {
  (void)bus;
  if (id != 0x3A1u || dlc != 8u || !data) return;
  // Ignore thermal/alternate mux1 frames (d[1..3] == 0xFF)
  if (data[1] == 0xFFu && data[2] == 0xFFu && data[3] == 0xFFu) return;
  const uint8_t lo = (uint8_t)(data[6] & 0x0Fu);
  if (lo != 2u && !((data[0] & 0x01u) == 0u && lo <= 3u)) return;
  const uint32_t stamp = ms ? ms : 1u;
  const bool driverPresent = (data[0] & 0x80u) != 0u;
  const bool passPresent   = (data[1] & 0x01u) != 0u;
  const bool doorOpen      = (data[3] & 0x80u) == 0u;
  const bool active = driverPresent || passPresent || doorOpen;
  if (active) {
    eapNrCabinActive = true;
    eapNrUnoccupiedSinceMs = 0u;
  } else {
    if (eapNrCabinActive || eapNrUnoccupiedSinceMs == 0u) {
      eapNrUnoccupiedSinceMs = stamp;
    }
    eapNrCabinActive = false;
  }
  eapNrCabinMs = stamp;
}

static inline bool eapNrCabinIsLive(uint32_t now) {
  return eapNrCabinMs != 0u &&
         ((uint32_t)(now - eapNrCabinMs) <= 3000u) &&
         eapNrCabinActive;
}

// Called next to chinaRestoreEcho() for every stock 0x331, on both CAN paths.
static void eapNrObserve331(uint8_t bus, uint32_t id, uint8_t dlc,
                            const uint8_t *data, uint32_t ms) {
  if (bus != P4_CHASSIS || id != 0x331u || dlc < 1 || dlc > 8 || !data) return;
  eapNrStockRx++;
  const uint32_t stamp=ms ? ms : 1u;
  // Only renewed source evidence re-arms a lapsed session. Other traffic
  // alone does not establish a restart or validate the cached payload.
  // After a >=6 s sleep gap, require 3 stock 0x331 frames (gap frame + 2
  // consecutive frames within 2.5 s each) before starting a bounded 15 s burst
  // so brief 1-2 frame background sleep checks never wake the vehicle.
  if (eapNrAwaitStock) {
    eapNrArmedMs=stamp;
    eapNrBurst=0;
    eapNrWakeConfirmLeft=0;
    eapNrWakeConfirmPending=false;
  } else if (eapNrStockMs) {
    const uint32_t gap = (uint32_t)(stamp - eapNrStockMs);
    if (gap >= EAP_NR_MCU_REBOOT_GAP_MS) {
      eapNrWakeConfirmLeft = EAP_NR_WAKE_CONFIRM_NEED;
      eapNrWakeConfirmPending = true;
    } else if (eapNrWakeConfirmPending) {
      if (gap <= EAP_NR_STOCK_FRESH_MS) {
        if (eapNrWakeConfirmLeft > 0u) eapNrWakeConfirmLeft--;
        if (eapNrWakeConfirmLeft == 0u) {
          eapNrWakeConfirmPending = false;
          eapNrArmedMs = stamp;
          eapNrBurst = 0;
        }
      } else {
        eapNrWakeConfirmLeft = EAP_NR_WAKE_CONFIRM_NEED;
      }
    }
  } else {
    eapNrWakeConfirmLeft = 0;
    eapNrWakeConfirmPending = false;
  }
  eapNrStockMs=stamp;
  eapNrAwaitStock=false;
  uint8_t patched[8] = {};
  for (uint8_t i = 0; i < dlc; i++) patched[i] = data[i];
  portENTER_CRITICAL(&serviceSettingsMux);
  const uint8_t mode = chinaRestoreMode;
  const bool persist = chinaRestoreEnabled && eapNrEnabled;
  patched[0] = chinaRestorePatchByte0(data[0], mode);
  bool changed = (eapNrFrameLen != dlc) || !eapNrFrameValid;
  for (uint8_t i = 0; i < dlc && !changed; i++)
    if (eapNrFrame[i] != patched[i]) changed = true;
  if (changed) {
    for (uint8_t i = 0; i < dlc; i++) eapNrFrame[i] = patched[i];
    eapNrFrameLen = dlc;
    eapNrFrameValid = true;
    // Defer NVS flash write out of the Core 1 CAN RX hot path to prevent cache stalls.
    eapNrPersisted=false;
    eapNrPersistPending=persist;
  }
  portEXIT_CRITICAL(&serviceSettingsMux);
}

// Preserve full 0x331 protection while the vehicle is driving (!gateParked) or
// while the cabin is occupied / door open (prevents 300.12 P-gear MCU reboots,
// #19). Once parked AND unoccupied with door closed (or during partial-wake
// sleep checks without 0x3A1), strictly cap unsolicited bursts at 15 s (10 s
// pre-0x331 boot blind) so OBD constant-power vehicles sleep cleanly (#13).
static bool eapNrWindowActive(uint32_t now, uint32_t rx) {
  if (activeProfileIsYl() || !rx || uint32_t(now-rx)>EAP_NR_PERIOD_MS ||
      eapNrAwaitStock || canUsbPassive() || canTxAdministrativeHold) return false;
  if (eapNrStockMs) {
    if (eapNrWakeConfirmPending) return false;
    if (uint32_t(now-eapNrStockMs)>EAP_NR_STOCK_FRESH_MS) return false;
    if (!gateParked || eapNrCabinIsLive(now)) return true;
    const uint32_t refMs = eapNrUnoccupiedSinceMs ? eapNrUnoccupiedSinceMs : eapNrArmedMs;
    return !refMs || uint32_t(now-refMs)<EAP_NR_WINDOW_MS;
  }
  return !eapNrArmedMs || uint32_t(now-eapNrArmedMs)<EAP_NR_BOOT_BLIND_MS;
}

static void eapNrTick() {
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool active=chinaRestoreEnabled && eapNrEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  const uint32_t now=millis();
  const uint32_t rx=p4CanLastRxMs[P4_CHASSIS];
  if (!active || !eapNrWindowActive(now,rx)) return;
  if (rx!=eapNrConsumedRxMs) {
    eapNrContinuousRx=eapNrConsumedRxMs && uint32_t(rx-eapNrConsumedRxMs)<=EAP_NR_PERIOD_MS;
    eapNrConsumedRxMs=rx;
  } else if (!eapNrContinuousRx || uint32_t(now-rx)>=EAP_NR_PERIOD_MS) return;
  const uint32_t elapsed=eapNrArmedMs ? uint32_t(now-eapNrArmedMs) : 0u;
  const bool parkedFast = gateParked && eapNrCabinIsLive(now);
  const uint32_t periodMs = (elapsed < EAP_NR_FAST_WINDOW_MS || parkedFast)
      ? EAP_NR_FAST_PERIOD_MS : EAP_NR_PERIOD_MS;
  if (eapNrAttemptMs && uint32_t(now-eapNrAttemptMs)<periodMs) return;
  // Throttle failed attempts too, including lock contention and TX backpressure.
  eapNrAttemptMs=now;

  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(2)) != pdTRUE) {
    eapNrReplayBusy++;   // another injector holds the barrier; yield, retry next tick
    return;
  }
  do {
    if (!eapNrWindowActive(millis(),rx) || !chinaRestoreEnabled || !eapNrEnabled ||
        !p4CanOnline[P4_CHASSIS] || !p4CanHandles[P4_CHASSIS] ||
        canTxBarrierState.epoch == 0u) break;
    if (p4CanBusB() == P4_CHASSIS && !twaiNonSummonAdmissionOpen()) break;
    if (eapNrArmedMs == 0u) eapNrArmedMs = now ? now : 1u;
    if (!eapNrFrameValid) { eapNrReplaySkip++; break; }

    const esp_err_t err = eapNrTransmitChassisDirect(pdMS_TO_TICKS(2));
    eapNrLastErr = (int16_t)err;
    if (err == ESP_ERR_TIMEOUT) { eapNrReplayBusy++; break; }
    eapNrLastReplayMs = now ? now : 1u;
    if (eapNrBurst < 65535u) eapNrBurst++;
    if (err == ESP_OK) {
      if (!eapNrBootPrimeOk) {
        const int64_t duration=esp_timer_get_time()-eapNrStartUs;
        if (duration>0 && duration<=UINT32_MAX) {
          uBootPrimeUs=(uint32_t)duration;
          __atomic_store_n(&uBootPrimeRecorded,true,__ATOMIC_RELEASE);
        }
        eapNrBootPrimeOk=true;
      }
      eapNrReplayOk++;
    } else eapNrReplayFail++;
  } while (0);
  xSemaphoreGive(canTxBarrierMutex);
}

static void eapNrStatsAppend(String &json) {
  uint8_t frameCopy[8] = {};
  uint8_t frameLen = 0;
  bool frameValid = false;
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool on = eapNrEnabled;
  const bool prereq = chinaRestoreEnabled;
  frameValid = eapNrFrameValid;
  frameLen = eapNrFrameLen;
  if (frameValid && frameLen >= 1u && frameLen <= 8u) memcpy(frameCopy, eapNrFrame, frameLen);
  portEXIT_CRITICAL(&serviceSettingsMux);
  const uint32_t now = (uint32_t)millis();
  const bool stockFresh = eapNrStockMs != 0 &&
      (uint32_t)(now - eapNrStockMs) <= EAP_NR_STOCK_FRESH_MS;
  const bool windowActive=eapNrWindowActive(now,p4CanLastRxMs[P4_CHASSIS]);

  uint8_t gate = 0u;
  const char *gateName = "off";
  if (!on || !prereq || activeProfileIsYl() || !frameValid) {
    gate = 0u; gateName = "off";
  } else if (windowActive) {
    if (eapNrStockMs != 0u) { gate = 1u; gateName = "stock"; }
    else { gate = 2u; gateName = "boot_prime"; }
  } else {
    gate = 3u; gateName = "sleep_blocked";
  }

  const char *state = "off";
  if (!on) state = "off";
  else if (!prereq) state = "prereq";
  else if (!frameValid) state = "wait_first";
  else if (!windowActive) state = "done";
  else state = "replaying";

  json += ",\"eap\":{\"enabled\":";
  json += on ? "true" : "false";
  json += ",\"prereq\":";
  json += prereq ? "true" : "false";
  json += ",\"state\":\""; json += state;
  json += "\",\"gate\":"; json += String((unsigned)gate);
  json += ",\"gateName\":\""; json += gateName;
  json += "\",\"cacheValid\":";
  json += frameValid ? "true" : "false";
  json += ",\"cacheLen\":"; json += String((unsigned)frameLen);
  json += ",\"cacheHex\":\"";
  if (frameValid && frameLen <= 8u) {
    for (uint8_t i = 0; i < frameLen; i++) {
      char b[3]; snprintf(b, sizeof(b), "%02X", frameCopy[i]); json += b;
    }
  }
  json += "\",\"stockRx\":"; json += String((unsigned long)eapNrStockRx);
  json += ",\"stockFresh\":"; json += stockFresh ? "true" : "false";
  json += ",\"bootPrimeOk\":"; json += eapNrBootPrimeOk ? "true" : "false";
  json += ",\"windowActive\":"; json += windowActive ? "true" : "false";
  json += ",\"replayOk\":"; json += String((unsigned long)eapNrReplayOk);
  json += ",\"replayFail\":"; json += String((unsigned long)eapNrReplayFail);
  json += ",\"replayBusy\":"; json += String((unsigned long)eapNrReplayBusy);
  json += ",\"replaySkip\":"; json += String((unsigned long)eapNrReplaySkip);
  json += ",\"burst\":"; json += String((unsigned)eapNrBurst);
  json += ",\"lastErr\":"; json += String((int)eapNrLastErr);
  json += ",\"lastErrName\":\"";
  switch ((uint16_t)eapNrLastErr) {
    case 0: json += "OK"; break;
    case 0x107: json += "TX-busy"; break;
    case 0x103: json += "gate-closed"; break;
    case 0x10B: json += "send-failed"; break;
    default: json += "other"; break;
  }
  json += "\",\"epoch\":\""; json += canTxEpochSnapshot() ? "live" : "boot";
  json += "\"}";
}
