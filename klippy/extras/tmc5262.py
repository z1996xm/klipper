# TMC5262 configuration
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import tmcxx62

TMC_FREQUENCY = tmcxx62.TMC_FREQUENCY
Registers = dict(tmcxx62.Registers)
Registers.update({
    "X_COMPARE":                         0x5,
    "X_COMPARE_REPEAT":                  0x6,
    "XTARGET":                           0x2d,
    "SW_MODE":                           0x34,
    "RAMP_STAT":                         0x35,
    "XLATCH":                            0x36,
    "VIRTUAL_STOP_L":                    0x3e,
    "VIRTUAL_STOP_R":                    0x3f,
})

Fields = {reg: dict(values) for reg, values in tmcxx62.Fields.items()}
Fields["GCONF"].update({
    "length_steppulse":                  0xf00,
    "step_dir":                          0x80000000,
})
Fields["DO_CONF"].update({
    "diag0_step":                        0x10,
    "diag0_dir":                         0x20,
    "diag0_xcomp":                       0x40,
    "diag0_ev_stop_ref":                 0x200,
    "diag0_ev_stop_sg":                  0x400,
    "diag0_ev_pos_reached":              0x800,
    "diag1_step":                        0x20000,
    "diag1_dir":                         0x40000,
    "diag1_xcomp":                       0x80000,
    "diag1_ev_stop_ref":                 0x400000,
    "diag1_ev_stop_sg":                  0x800000,
    "diag1_ev_pos_reached":              0x1000000,
})
Fields["IOIN"].update({
    "refl":                              0x1,
    "refr":                              0x2,
})
Fields["SW_MODE"] = {
    "stop_l_enable":                     0x1,
    "stop_r_enable":                     0x2,
    "pol_stop_l":                        0x4,
    "pol_stop_r":                        0x8,
    "swap_lr":                           0x10,
    "latch_l_active":                    0x20,
    "latch_l_inactive":                  0x40,
    "latch_r_active":                    0x80,
    "latch_r_inactive":                  0x100,
    "en_latch_encoder":                  0x200,
    "sg_stop":                           0x400,
    "en_softstop":                       0x800,
    "en_virtual_stop_l":                 0x1000,
    "en_virtual_stop_r":                 0x2000,
    "virtual_stop_enc":                  0x4000,
    "hard_stop_clr_cur_int":             0x8000,
}
Fields["XLATCH"] = {
    "xlatch":                            0xffffffff,
}

SignedFields = tmcxx62.SignedFields
FieldFormatters = tmcxx62.FieldFormatters
ReadRegisters = list(tmcxx62.ReadRegisters)
RegisterDefaults = list(tmcxx62.RegisterDefaults)
ReadRegisters.insert(ReadRegisters.index("CURRENT_PI_REG"), "SW_MODE")
RegisterDefaults = [(reg, value | (1 << 31) if reg == "GCONF" else value)
                    for reg, value in RegisterDefaults]
for setting in (("XTARGET", 0), ("SW_MODE", 0x00008000)):
    RegisterDefaults.insert(RegisterDefaults.index(("ENCMODE", 0)), setting)


class TMC5262(tmcxx62.TMC62):
    def __init__(self, config):
        super().__init__(config, Registers, Fields, RegisterDefaults,
                         ReadRegisters)

    def _configure_model(self, config):
        # External STEP/DIR control; the internal ramp generator is unused.
        self.fields.set_field("step_dir", 1)
        self.fields.set_config_field(config, "hard_stop_clr_cur_int", 1)


def load_config_prefix(config):
    return TMC5262(config)
