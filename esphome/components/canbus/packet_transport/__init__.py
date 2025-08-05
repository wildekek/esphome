import esphome.codegen as cg
from esphome.components.packet_transport import (
    PacketTransport,
    new_packet_transport,
    transport_schema,
)
import esphome.config_validation as cv

from .. import CanbusComponent, canbus_ns

CODEOWNERS = ["@clydebarrow", "@wildekek"]
DEPENDENCIES = ["canbus"]

CONF_CANBUS_ID = "canbus_id"
CONF_CAN_ID = "can_id"
CONF_USE_EXTENDED_ID = "use_extended_id"

CanbusTransport = canbus_ns.class_("CanbusTransport", PacketTransport)


def validate_extended_id_config(config):
    """Validate extended ID configuration for optimal packet transport."""
    can_id = config[CONF_CAN_ID]
    use_extended = config[CONF_USE_EXTENDED_ID]

    if can_id > 0x7FF and not use_extended:
        raise cv.Invalid(f"CAN ID 0x{can_id:X} requires use_extended_id: true")

    if use_extended and can_id <= 0x7FF:
        # Warn but allow - standard ID will be promoted to extended ID space
        pass

    return config


CONFIG_SCHEMA = cv.All(
    transport_schema(CanbusTransport).extend(
        {
            cv.GenerateID(CONF_CANBUS_ID): cv.use_id(CanbusComponent),
            cv.Required(CONF_CAN_ID): cv.int_range(min=0, max=0x1FFFFFFF),
            cv.Optional(CONF_USE_EXTENDED_ID, default=False): cv.boolean,
        }
    ),
    validate_extended_id_config,
)


async def to_code(config):
    var, _ = await new_packet_transport(config)
    canbus = await cg.get_variable(config[CONF_CANBUS_ID])
    cg.add(var.set_parent(canbus))
    cg.add(var.set_can_id(config[CONF_CAN_ID]))
    cg.add(var.set_use_extended_id(config[CONF_USE_EXTENDED_ID]))
