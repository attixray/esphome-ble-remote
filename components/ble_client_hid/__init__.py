import esphome.codegen as cg
from esphome.core import CORE
from esphome.components.esp32 import add_idf_sdkconfig_option
import esphome.config_validation as cv
from esphome.components import ble_client
from esphome.const import CONF_ID


DEPENDENCIES = ['ble_client']
AUTO_LOAD = ["sensor", "text_sensor"]
CODE_OWNERS=["@fsievers22"]

MULTI_CONF=3

ble_client_hid_ns = cg.esphome_ns.namespace("ble_client_hid")

BLEClientHID = ble_client_hid_ns.class_(
    "BLEClientHID",
    cg.Component,
    ble_client.BLEClientNode,
)

CONF_KEEPALIVE_INTERVAL = "keepalive_interval"
CONF_CONN_LATENCY = "conn_latency"

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(BLEClientHID),
            # Periodic GATT read on the idle link to keep the peripheral from
            # sleeping. 0 disables it.
            cv.Optional(CONF_KEEPALIVE_INTERVAL, default="0s"): cv.positive_time_period_milliseconds,
            # Connection events the peripheral may skip while idle. Saves its
            # battery without delaying key presses. Unset = follow the
            # peripheral's own preference.
            cv.Optional(CONF_CONN_LATENCY): cv.int_range(min=0, max=499),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(ble_client.BLE_CLIENT_SCHEMA)
)

CONF_BLE_CLIENT_HID_ID = "ble_client_hid_id"

BLE_CLIENT_HID_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_BLE_CLIENT_HID_ID): cv.use_id(BLEClientHID),
    }
)

async def register_last_event_usage_text_sensor(var, config):
    parent = await cg.get_variable(config[CONF_BLE_CLIENT_HID_ID])
    cg.add(parent.register_last_event_usage_text_sensor(var))

async def register_last_event_code_text_sensor(var, config):
    parent = await cg.get_variable(config[CONF_BLE_CLIENT_HID_ID])
    cg.add(parent.register_last_event_code_text_sensor(var))

async def register_last_event_value_sensor(var, config):
    parent = await cg.get_variable(config[CONF_BLE_CLIENT_HID_ID])
    cg.add(parent.register_last_event_value_sensor(var))

async def register_battery_sensor(var, config):
    parent = await cg.get_variable(config[CONF_BLE_CLIENT_HID_ID])
    cg.add(parent.register_battery_sensor(var))

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await ble_client.register_ble_node(var, config)
    cg.add(var.set_keepalive_interval(config[CONF_KEEPALIVE_INTERVAL].total_milliseconds))
    if CONF_CONN_LATENCY in config:
        cg.add(var.set_conn_latency(config[CONF_CONN_LATENCY]))
