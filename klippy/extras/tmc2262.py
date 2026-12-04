# TMC2262 configuration
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import tmcxx62

TMC_FREQUENCY = tmcxx62.TMC_FREQUENCY
Registers = dict(tmcxx62.Registers)
Registers.update({
    "DIRECT_MODE":                       0x2d,
})

Fields = {reg: dict(values) for reg, values in tmcxx62.Fields.items()}
Fields["IOIN"].update({
    "step":                              0x1,
    "dir":                               0x2,
})

SignedFields = tmcxx62.SignedFields
FieldFormatters = tmcxx62.FieldFormatters
ReadRegisters = list(tmcxx62.ReadRegisters)
RegisterDefaults = list(tmcxx62.RegisterDefaults)
RegisterDefaults.insert(RegisterDefaults.index(("ENCMODE", 0)),
                        ("DIRECT_MODE", 0))


class TMC2262(tmcxx62.TMC62):
    def __init__(self, config):
        super().__init__(config, Registers, Fields, RegisterDefaults,
                         ReadRegisters)

    def _get_cool_pi_off_speed(self, config):
        # Compatibility with the old TMC2262 option spelling.
        value = config.getint("driver_COOL_PI_DOWN_SPEED", None,
                              minval=0, maxval=4095)
        if value is None:
            return 64
        if config.get("driver_COOL_PI_OFF_SPEED", None) is not None:
            raise config.error("Specify only driver_COOL_PI_OFF_SPEED"
                               " or driver_COOL_PI_DOWN_SPEED")
        return value


def load_config_prefix(config):
    return TMC2262(config)
