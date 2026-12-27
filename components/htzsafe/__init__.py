import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import uart, binary_sensor, text_sensor
from esphome.const import CONF_ID, ENTITY_CATEGORY_DIAGNOSTIC

DEPENDENCIES = ["uart"]
AUTO_LOAD = ["binary_sensor", "text_sensor"]

htzsafe_ns = cg.esphome_ns.namespace("htzsafe")
HTZSafe = htzsafe_ns.class_("HTZSafe", cg.Component, uart.UARTDevice)
HTZSafeBinarySensor = htzsafe_ns.class_("HTZSafeBinarySensor", binary_sensor.BinarySensor, cg.Component)

CONF_DEVICES = "devices"
CONF_IDENTIFIER = "identifier"

DEVICE_SCHEMA = binary_sensor.binary_sensor_schema(
    HTZSafeBinarySensor,
    device_class="occupancy"
).extend({
    cv.Required(CONF_IDENTIFIER): cv.hex_int,
})

CONF_LOG_RAW = "log_raw"
CONF_REQUIRED_0X92_COUNT = "required_0x92_count"
CONF_EXTRA_BYTES = "extra_bytes"
CONF_ACTIVATION_DURATION = "activation_duration"
CONF_CHECKIN_INTERVAL = "checkin_interval"
CONF_CHECKIN_TOLERANCE = "checkin_tolerance"
CONF_LAST_MESSAGE = "last_message"

CONFIG_SCHEMA = cv.All(
    cv.Schema({
        cv.GenerateID(): cv.declare_id(HTZSafe),
        cv.Required(CONF_DEVICES): cv.ensure_list(DEVICE_SCHEMA),
        # Hex-dump every burst of UART bytes at INFO level (for reverse engineering)
        cv.Optional(CONF_LOG_RAW, default=False): cv.boolean,
        # 0 = a valid header + known ID is enough. Set 10 for the original sensor's behaviour.
        cv.Optional(CONF_REQUIRED_0X92_COUNT, default=0): cv.int_range(min=0, max=255),
        cv.Optional(CONF_EXTRA_BYTES, default=4): cv.int_range(min=0, max=32),
        cv.Optional(CONF_ACTIVATION_DURATION, default="5s"): cv.positive_time_period_milliseconds,
        # Ignore a message that arrives this long after the device's previous one. 0s = off.
        cv.Optional(CONF_CHECKIN_INTERVAL, default="0s"): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_CHECKIN_TOLERANCE, default="5min"): cv.positive_time_period_milliseconds,
        # Text sensor with the raw bytes of the latest message
        cv.Optional(CONF_LAST_MESSAGE): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:message-text-outline",
        ),
    }).extend(uart.UART_DEVICE_SCHEMA),
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    cg.add(var.set_log_raw(config[CONF_LOG_RAW]))
    cg.add(var.set_required_0x92_count(config[CONF_REQUIRED_0X92_COUNT]))
    cg.add(var.set_extra_bytes(config[CONF_EXTRA_BYTES]))
    cg.add(var.set_activation_duration(config[CONF_ACTIVATION_DURATION]))

    cg.add(var.set_checkin_interval(config[CONF_CHECKIN_INTERVAL]))
    cg.add(var.set_checkin_tolerance(config[CONF_CHECKIN_TOLERANCE]))
    if CONF_LAST_MESSAGE in config:
        cg.add(var.set_last_message_sensor(await text_sensor.new_text_sensor(config[CONF_LAST_MESSAGE])))

    for device_config in config[CONF_DEVICES]:
        identifier = device_config[CONF_IDENTIFIER]
        sens = await binary_sensor.new_binary_sensor(device_config)
        cg.add(sens.set_parent(var))
        cg.add(sens.set_device_id(identifier))
        cg.add(var.register_sensor(sens, identifier))
