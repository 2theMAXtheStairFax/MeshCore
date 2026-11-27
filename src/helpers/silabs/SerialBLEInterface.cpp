#ifdef BLE_PIN_CODE

#include <Arduino.h>
#include <FreeRTOS.h>
#include <task.h>
#include "SerialBLEInterface.h"

#define BLE_MAX_MTU          247
#define BLE_MAX_BONDS          8
#define BLE_RETRY_MILLIS      20
#define BLE_ADV_INTERVAL     160   // 100ms, units of 0.625ms

// little endian
static const uint8_t NUS_SERVICE[] = {
  0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E };
static const uuid_128 NUS_RX = { {
  0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x02, 0x00, 0x40, 0x6E } };
static const uuid_128 NUS_TX = { {
  0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x03, 0x00, 0x40, 0x6E } };

static SerialBLEInterface* instance = nullptr;
static volatile bool stack_booted = false;

extern "C" void sl_bt_on_event(sl_bt_msg_t* evt) {
  if (SL_BT_MSG_ID(evt->header) == sl_bt_evt_system_boot_id) stack_booted = true;
  if (instance) instance->onEvent(evt);
}

bool SerialBLEInterface::FrameQueue::push(const uint8_t* src, size_t len) {
  if (count >= FRAME_QUEUE_SIZE) return false;
  Frame& f = frames[(head + count) % FRAME_QUEUE_SIZE];
  f.len = len;
  memcpy(f.buf, src, len);
  count++;
  return true;
}

void SerialBLEInterface::FrameQueue::pop() {
  if (count == 0) return;
  head = (head + 1) % FRAME_QUEUE_SIZE;
  count--;
}

void SerialBLEInterface::begin(const char* prefix, char* name, uint32_t pin_code) {
  _pin = pin_code;

  instance = this;

  if (strcmp(name, "@@MAC") == 0) {
    while (!stack_booted) delay(10);
    bd_addr addr;
    uint8_t type;
    if (sl_bt_system_get_identity_address(&addr, &type) == SL_STATUS_OK) {
      sprintf(name, "%02X%02X%02X%02X%02X%02X",    // modify (IN-OUT param)
          addr.addr[5], addr.addr[4], addr.addr[3], addr.addr[2], addr.addr[1], addr.addr[0]);
    }
  }
  snprintf(_name, sizeof(_name), "%s%s", prefix, name);

  _begun = true;
  if (stack_booted) configure();
}

void SerialBLEInterface::configure() {
  vTaskSuspendAll();
  bool first = _begun && !_configured;
  if (first) _configured = true;
  xTaskResumeAll();
  if (!first) return;

  uint16_t mtu;
  sl_bt_gatt_server_set_max_mtu(BLE_MAX_MTU, &mtu);

  sl_bt_sm_configure(SL_BT_SM_CONFIGURATION_MITM_REQUIRED | SL_BT_SM_CONFIGURATION_BONDING_REQUIRED
                     | SL_BT_SM_CONFIGURATION_PREFER_MITM, sl_bt_sm_io_capability_displayonly);
  sl_bt_sm_set_passkey(_pin);
  sl_bt_sm_store_bonding_configuration(BLE_MAX_BONDS, 2);   // replace the oldest bond
  sl_bt_sm_set_bondable_mode(1);

  buildGattDb();
  if (_enabled) startAdvertising();
}

void SerialBLEInterface::buildGattDb() {
  uint16_t session, service;
  sl_bt_gattdb_new_session(&session);

  static const uint8_t gap_service[] = { 0x00, 0x18 };
  static const sl_bt_uuid_16_t device_name = { { 0x00, 0x2A } };
  uint16_t name_char;
  sl_bt_gattdb_add_service(session, sl_bt_gattdb_primary_service, 0, sizeof(gap_service), gap_service, &service);
  sl_bt_gattdb_add_uuid16_characteristic(session, service, SL_BT_GATTDB_CHARACTERISTIC_READ, 0, 0, device_name,
      sl_bt_gattdb_fixed_length_value, strlen(_name), strlen(_name), (const uint8_t*)_name, &name_char);
  sl_bt_gattdb_start_service(session, service);

  uint8_t empty = 0;
  sl_bt_gattdb_add_service(session, sl_bt_gattdb_primary_service, SL_BT_GATTDB_ADVERTISED_SERVICE,
      sizeof(NUS_SERVICE), NUS_SERVICE, &service);
  sl_bt_gattdb_add_uuid128_characteristic(session, service,
      SL_BT_GATTDB_CHARACTERISTIC_WRITE | SL_BT_GATTDB_CHARACTERISTIC_WRITE_NO_RESPONSE,
      SL_BT_GATTDB_ENCRYPTED_WRITE | SL_BT_GATTDB_AUTHENTICATED_WRITE, 0, NUS_RX,
      sl_bt_gattdb_variable_length_value, MAX_FRAME_SIZE, 0, &empty, &_rx_char);
  sl_bt_gattdb_add_uuid128_characteristic(session, service, SL_BT_GATTDB_CHARACTERISTIC_NOTIFY,
      SL_BT_GATTDB_ENCRYPTED_NOTIFY | SL_BT_GATTDB_AUTHENTICATED_NOTIFY, 0, NUS_TX,
      sl_bt_gattdb_variable_length_value, MAX_FRAME_SIZE, 0, &empty, &_tx_char);
  sl_bt_gattdb_start_service(session, service);

  sl_bt_gattdb_commit(session);
}

void SerialBLEInterface::startAdvertising() {
  if (_adv_set == 0xFF) {
    if (sl_bt_advertiser_create_set(&_adv_set) != SL_STATUS_OK) return;
    sl_bt_advertiser_set_timing(_adv_set, BLE_ADV_INTERVAL, BLE_ADV_INTERVAL, 0, 0);

    uint8_t adv[3 + 2 + sizeof(NUS_SERVICE)] = { 2, 0x01, 0x06, 1 + sizeof(NUS_SERVICE), 0x07 };
    memcpy(&adv[5], NUS_SERVICE, sizeof(NUS_SERVICE));
    sl_bt_legacy_advertiser_set_data(_adv_set, 0, sizeof(adv), adv);

    uint8_t scan[31];
    size_t n = min(strlen(_name), sizeof(scan) - 2);
    scan[0] = n + 1;
    scan[1] = n < strlen(_name) ? 0x08 : 0x09;   // shortened or complete name
    memcpy(&scan[2], _name, n);
    sl_bt_legacy_advertiser_set_data(_adv_set, 1, n + 2, scan);
  }
  sl_bt_legacy_advertiser_start(_adv_set, sl_bt_legacy_advertiser_connectable);
}

void SerialBLEInterface::onEvent(sl_bt_msg_t* evt) {
  switch (SL_BT_MSG_ID(evt->header)) {
    case sl_bt_evt_system_boot_id:
      configure();   // no-op until begin() has run
      break;

    case sl_bt_evt_connection_opened_id:
      _conn = evt->data.evt_connection_opened.connection;
      _secured = false;
      taskENTER_CRITICAL();
      _send.clear();
      _recv.clear();
      taskEXIT_CRITICAL();
      break;

    case sl_bt_evt_connection_parameters_id:
      if (!_secured && evt->data.evt_connection_parameters.security_mode >= sl_bt_connection_mode1_level3) {
        _secured = true;
        // 15-30ms interval, 4s supervision timeout
        sl_bt_connection_set_parameters(_conn, 12, 24, 0, 400, 0, 0xFFFF);
      }
      break;

    case sl_bt_evt_sm_bonding_failed_id:
      sl_bt_connection_close(evt->data.evt_sm_bonding_failed.connection);
      break;

    case sl_bt_evt_connection_closed_id:
      _conn = NO_CONNECTION;
      _secured = false;
      if (_enabled) startAdvertising();
      break;

    case sl_bt_evt_gatt_server_attribute_value_id: {
      auto& write = evt->data.evt_gatt_server_attribute_value;
      if (write.attribute == _rx_char && _secured && write.value.len > 0 && write.value.len <= MAX_FRAME_SIZE) {
        taskENTER_CRITICAL();
        _recv.push(write.value.data, write.value.len);
        taskEXIT_CRITICAL();
      }
      break;
    }
  }
}

void SerialBLEInterface::enable() {
  if (_enabled) return;
  _enabled = true;
  if (_configured && _conn == NO_CONNECTION) startAdvertising();
}

void SerialBLEInterface::disable() {
  _enabled = false;
  if (_adv_set != 0xFF) sl_bt_advertiser_stop(_adv_set);
  if (_conn != NO_CONNECTION) sl_bt_connection_close(_conn);
}

size_t SerialBLEInterface::writeFrame(const uint8_t src[], size_t len) {
  if (!_secured || len == 0 || len > MAX_FRAME_SIZE) return 0;

  taskENTER_CRITICAL();
  bool queued = _send.push(src, len);
  taskEXIT_CRITICAL();
  return queued ? len : 0;
}

size_t SerialBLEInterface::checkRecvFrame(uint8_t dest[]) {
  // only this task consumes _send, so the front frame stays put while sending
  if (_send.count > 0 && _secured && millis() - _retry_at >= BLE_RETRY_MILLIS) {
    const Frame& f = _send.front();
    if (sl_bt_gatt_server_send_notification(_conn, _tx_char, f.len, f.buf) == SL_STATUS_OK) {
      taskENTER_CRITICAL();
      _send.pop();
      taskEXIT_CRITICAL();
    } else {
      _retry_at = millis();   // stack busy or client not subscribed yet
    }
  }

  size_t len = 0;
  taskENTER_CRITICAL();
  if (_recv.count > 0) {
    len = _recv.front().len;
    memcpy(dest, _recv.front().buf, len);
    _recv.pop();
  }
  taskEXIT_CRITICAL();
  return len;
}

#endif
