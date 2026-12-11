import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.components.binary_sensor import validate_filters
from esphome.const import (
    CONF_FILTERS,
    CONF_HAS_TARGET,
    CONF_ID,
    DEVICE_CLASS_OCCUPANCY,
)

from .. import CONF_LD2402_ID, LD2402Component, ld2402_ns

LD2402BinarySensor = ld2402_ns.class_(
    "LD2402BinarySensor", cg.Component
)

ICON_SHIELD_ACCOUNT = "mdi:shield-account"

CONF_PRESENCE_OFF_DELAY = "presence_off_delay"
CONF_PRESENCE_SETTLE = "presence_settle"


def _validate_off_delay(value):
    value = cv.positive_time_period_milliseconds(value)
    if value.total_milliseconds > 60000:
        raise cv.Invalid("presence_off_delay must be between 0ms and 60s")
    return value


def _inject_off_delay_filter(config):
    if CONF_HAS_TARGET not in config:
        return config
    if CONF_FILTERS in config[CONF_HAS_TARGET]:
        return config
    off_delay = config[CONF_PRESENCE_OFF_DELAY]
    if off_delay.total_milliseconds == 0:
        return config
    ent = dict(config[CONF_HAS_TARGET])
    ent[CONF_FILTERS] = validate_filters([{"delayed_off": off_delay}])
    config[CONF_HAS_TARGET] = ent
    return config


CONFIG_SCHEMA = cv.All(
    cv.COMPONENT_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(LD2402BinarySensor),
            cv.GenerateID(CONF_LD2402_ID): cv.use_id(LD2402Component),
            cv.Optional(CONF_PRESENCE_OFF_DELAY, default="0ms"): _validate_off_delay,
            cv.Optional(CONF_PRESENCE_SETTLE): cv.invalid(
                "presence_settle was removed because it could delay ON when someone re-enters; "
                "use presence_off_delay instead (ON is never delayed)"
            ),
            cv.Optional(CONF_HAS_TARGET): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_OCCUPANCY,
                icon=ICON_SHIELD_ACCOUNT,
            ),
        }
    ),
    _inject_off_delay_filter,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    if CONF_HAS_TARGET in config:
        sens = await binary_sensor.new_binary_sensor(config[CONF_HAS_TARGET])
        cg.add(var.set_presence_sensor(sens))
    ld2402 = await cg.get_variable(config[CONF_LD2402_ID])
    cg.add(ld2402.register_listener(var))
