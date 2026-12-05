# TMC2262 configuration
#
# Copyright (C) 2026  Rogerio Goncalves <rogerlz@gmail.com>
# Copyright (C) 2026  Uriah Kessman <fishyfabspnw@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import tmc, tmc2130, tmc5262

Registers = dict(tmc5262.Registers)
ReadRegisters = list(tmc5262.ReadRegisters)
Fields = {reg: dict(fields) for reg, fields in tmc5262.Fields.items()}

# The TMC2262 has dedicated STEP/DIR inputs, without a ramp generator.
for field in ("step_dir", "length_steppulse"):
    del Fields["GCONF"][field]
del Fields["IOIN"]["refl"]
del Fields["IOIN"]["refr"]
Fields["IOIN"].update({"step": 0x01, "dir": 0x02})
for output in ("do0", "do1"):
    for signal in ("step", "dir", "xcomp", "ev_stop_ref", "ev_stop_sg",
                   "ev_pos_reached"):
        del Fields["DO_CONF"][output + "_" + signal]
# Only expose the fields documented in the TMC2262 register map.
for field in ("seq_stopped", "ov", "otpw", "stst"):
    del Fields["DRV_STATUS"][field]
for field in ("pwm_freq", "freewheel", "ol_thrsh"):
    del Fields["PWMCONF"][field]


class TMC2262(tmc5262.TMC5262):
    def __init__(self, config):
        # Assemble the shared helpers with the TMC2262 register map. The
        # upstream constructor uses module globals and enables step_dir,
        # which is not defined on this chip. PLL initialization is inherited.
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.fields = tmc.FieldHelper(Fields, tmc5262.SignedFields,
                                      tmc5262.FieldFormatters)
        self.mcu_tmc = tmc2130.MCU_TMC_SPI(config, Registers, self.fields,
                                         tmc5262.TMC_FREQUENCY)
        current_helper = tmc5262.TMC5262CurrentHelper(config, self.mcu_tmc)
        cmdhelper = tmc.TMCCommandHelper(
            config, self.mcu_tmc, current_helper,
            temp_from_adc=tmc5262._adc_to_celsius,
            init_callback=self._handle_pll_init)
        cmdhelper.setup_register_dump(ReadRegisters)
        self.get_phase_offset = cmdhelper.get_phase_offset
        self.clear_mcu_phase_offset = cmdhelper.clear_mcu_phase_offset
        self.get_status = cmdhelper.get_status

        tmc.TMCWaveTableHelper(config, self.mcu_tmc)
        self.fields.set_config_field(config, "offset_sin90", 0)
        self.fields.set_field("en_pwm_mode", 0)
        self.fields.set_field("tpwmthrs", 0)
        self.fields.set_field("tcoolthrs", 0)
        self.fields.set_field("thigh", 0)
        self.fields.registers["DO_CONF"] = 0
        self.fields.registers["DO_SCOPE_CONF"] = 0

        set_config_field = self.fields.set_config_field
        self.fields.set_field("clock_divider", 15)
        self.fields.set_field("clk_sys_sel", 1)
        self.fields.set_field("clk_fsm_ena", 1)
        set_config_field(config, "multistep_filt", True)

        set_config_field(config, "toff", 3)
        set_config_field(config, "hstrt", 5)
        set_config_field(config, "hend", 2)
        set_config_field(config, "fd3", 0)
        set_config_field(config, "disfdcc", 0)
        set_config_field(config, "chm", 0)
        set_config_field(config, "tbl", 2)
        set_config_field(config, "tpfd", 4)
        self.fields.registers["COOLCONF"] = 0

        set_config_field(config, "iholddelay", 7)
        set_config_field(config, "irundelay", 4)
        set_config_field(config, "tpowerdown", 10)
        set_config_field(config, "slope_control", 3)

        # Write the chopper configuration last, as in the upstream driver.
        value = self.fields.registers.pop("CHOPCONF")
        self.fields.registers["CHOPCONF"] = value


def load_config_prefix(config):
    return TMC2262(config)
