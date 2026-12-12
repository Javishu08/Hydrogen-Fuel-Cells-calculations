/**
 * Hydrogen PEMFC Electric Aircraft Sizing & Mission Simulation (Standalone C11)
 *
 * Consolidates configuration, cruise/takeoff aerodynamics, time-stepped
 * mission fuel integration, PEMFC sizing, and self-tests into one source file.
 *
 * Compile:
 *   gcc -std=c11 -Wall -Wextra -Werror -Wpedantic -O2 pemfc_sim.c -lm -o pemfc_sim
 */

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <io.h>
#include <windows.h>
#endif

/* =========================================================================
 * Configuration (matches legacy/config.py defaults)
 * ========================================================================= */

typedef struct {
    /* Mass & payload */
    double mtow_kg;                       /* Maximum takeoff mass [kg] */
    double m0_kg;                         /* Initial mission mass [kg] */
    double payload_kg;                    /* Payload mass [kg] (reserved) */

    /* Aerodynamics & takeoff geometry */
    double wing_area_m2;                  /* Wing reference area S [m^2] */
    double lift_to_drag;                  /* Constant L/D ratio [-] */
    double cl_max;                        /* Maximum lift coefficient [-] */
    double cd_to;                         /* Takeoff drag coefficient [-] */
    double takeoff_runway_m;              /* Ground roll distance [m] */

    /* Mission & atmosphere */
    double range_km;                      /* Total mission horizontal range [km] */
    double v_cruise_ms;                   /* Cruise / horizontal speed [m/s] */
    double rho_kg_m3;                     /* Air density [kg/m^3] */
    double climb_fraction;                /* Ascent range fraction [-] */
    double cruise_fraction;               /* Cruise range fraction [-] */
    double descent_fraction;              /* Descent range fraction [-] */
    double climb_rate_ms;                 /* Ascent vertical speed [m/s] */
    double descent_rate_ms;               /* Descent vertical speed parameter [m/s] */

    /* Drivetrain & PEMFC parameters */
    double propeller_eff;                 /* Propeller efficiency [-] */
    double motor_eff;                     /* Electric motor efficiency [-] */
    double electronics_eff;               /* Power electronics efficiency [-] */
    double fuel_cell_eff;                 /* PEMFC stack efficiency [-] */
    double power_margin;                  /* Sizing margin multiplier [-] */
    double fuel_cell_power_density_kw_kg; /* Stack specific power [kW/kg] */

    /* Physical constants & solver */
    double g_ms2;                         /* Gravitational acceleration [m/s^2] */
    double pci_h2_kwh_kg;                 /* Hydrogen lower heating value [kWh/kg] */
    double dt_s;                          /* Euler integration time step [s] */
    bool fix_descent_sign;                /* false: legacy +descent_rate; true: -descent_rate */
} AircraftConfig;

static bool is_positive_finite(double x) {
    return isfinite(x) && x > 0.0;
}

static bool is_nonnegative_finite(double x) {
    return isfinite(x) && x >= 0.0;
}

static bool is_unit_efficiency(double x) {
    return isfinite(x) && x > 0.0 && x <= 1.0;
}

static AircraftConfig config_default(void) {
    AircraftConfig cfg = {
        .mtow_kg = 8600.0,
        .m0_kg = 8600.0,
        .payload_kg = 2000.0,

        .wing_area_m2 = 37.0,
        .lift_to_drag = 13.5,
        .cl_max = 2.0,
        .cd_to = 0.05,
        .takeoff_runway_m = 800.0,

        .range_km = 500.0,
        .v_cruise_ms = 100.0,
        .rho_kg_m3 = 1.225,
        .climb_fraction = 0.1,
        .cruise_fraction = 0.8,
        .descent_fraction = 0.1,
        .climb_rate_ms = 5.0,
        .descent_rate_ms = 5.0,

        .propeller_eff = 0.85,
        .motor_eff = 0.95,
        .electronics_eff = 0.98,
        .fuel_cell_eff = 0.5,
        .power_margin = 1.15,
        .fuel_cell_power_density_kw_kg = 0.7,

        .g_ms2 = 9.81,
        .pci_h2_kwh_kg = 33.3,
        .dt_s = 1.0,
        .fix_descent_sign = false,
    };
    return cfg;
}

static bool config_validate(const AircraftConfig *cfg) {
    if (cfg == NULL) {
        return false;
    }

    return is_positive_finite(cfg->mtow_kg) &&
           is_positive_finite(cfg->m0_kg) &&
           is_nonnegative_finite(cfg->payload_kg) &&
           is_positive_finite(cfg->wing_area_m2) &&
           is_positive_finite(cfg->lift_to_drag) &&
           is_positive_finite(cfg->cl_max) &&
           is_nonnegative_finite(cfg->cd_to) &&
           is_positive_finite(cfg->takeoff_runway_m) &&
           is_positive_finite(cfg->range_km) &&
           is_positive_finite(cfg->v_cruise_ms) &&
           is_positive_finite(cfg->rho_kg_m3) &&
           is_nonnegative_finite(cfg->climb_fraction) &&
           is_nonnegative_finite(cfg->cruise_fraction) &&
           is_nonnegative_finite(cfg->descent_fraction) &&
           (cfg->climb_fraction + cfg->cruise_fraction + cfg->descent_fraction > 0.0) &&
           isfinite(cfg->climb_rate_ms) &&
           isfinite(cfg->descent_rate_ms) &&
           is_unit_efficiency(cfg->propeller_eff) &&
           is_unit_efficiency(cfg->motor_eff) &&
           is_unit_efficiency(cfg->electronics_eff) &&
           is_unit_efficiency(cfg->fuel_cell_eff) &&
           is_positive_finite(cfg->power_margin) &&
           is_positive_finite(cfg->fuel_cell_power_density_kw_kg) &&
           is_positive_finite(cfg->g_ms2) &&
           is_positive_finite(cfg->pci_h2_kwh_kg) &&
           is_positive_finite(cfg->dt_s);
}

static double config_drivetrain_eff(const AircraftConfig *cfg) {
    return cfg->propeller_eff * cfg->motor_eff * cfg->electronics_eff;
}

typedef enum {
    RULE_POSITIVE = 0,
    RULE_NONNEGATIVE = 1,
    RULE_UNIT_EFF = 2
} ValidationRule;

typedef struct {
    const char *cli_flag;
    const char *alt_flag;
    const char *label;
    const char *unit;
    size_t offset;
    ValidationRule rule;
    bool sync_mtow;
    bool prompt_in_ui;
} InputFieldSpec;

static const InputFieldSpec INPUT_FIELDS[] = {
    {"--range-km", NULL, "Range", "km",
     offsetof(AircraftConfig, range_km), RULE_POSITIVE, false, true},
    {"--v-cruise", NULL, "Cruise speed", "m/s",
     offsetof(AircraftConfig, v_cruise_ms), RULE_POSITIVE, false, true},
    {"--rho", NULL, "Air density", "kg/m^3",
     offsetof(AircraftConfig, rho_kg_m3), RULE_POSITIVE, false, true},
    {"--mtow", "--mass", "Initial mass", "kg",
     offsetof(AircraftConfig, m0_kg), RULE_POSITIVE, true, true},
    {"--cl-max", NULL, "CL max", "-",
     offsetof(AircraftConfig, cl_max), RULE_POSITIVE, false, true},
    {"--cd-to", NULL, "CD Takeoff", "-",
     offsetof(AircraftConfig, cd_to), RULE_NONNEGATIVE, false, true},
    {"--ld", NULL, "L/D (lift/drag)", "-",
     offsetof(AircraftConfig, lift_to_drag), RULE_POSITIVE, false, true},
    {"--prop-eff", NULL, "Propeller efficiency", "0-1",
     offsetof(AircraftConfig, propeller_eff), RULE_UNIT_EFF, false, true},
    {"--motor-eff", NULL, "Motor efficiency", "0-1",
     offsetof(AircraftConfig, motor_eff), RULE_UNIT_EFF, false, true},
    {"--elec-eff", NULL, "Electronics efficiency", "0-1",
     offsetof(AircraftConfig, electronics_eff), RULE_UNIT_EFF, false, true},
    {"--fc-eff", NULL, "Fuel cell efficiency", "0-1",
     offsetof(AircraftConfig, fuel_cell_eff), RULE_UNIT_EFF, false, true},
    {"--m0", NULL, "Initial mass override (keeps MTOW unchanged)", "kg",
     offsetof(AircraftConfig, m0_kg), RULE_POSITIVE, false, false},
    {"--dt", NULL, "Euler integration time step", "s",
     offsetof(AircraftConfig, dt_s), RULE_POSITIVE, false, false},
};

static const size_t INPUT_FIELD_COUNT = sizeof(INPUT_FIELDS) / sizeof(INPUT_FIELDS[0]);

static bool validate_rule(double x, ValidationRule rule) {
    switch (rule) {
        case RULE_POSITIVE:
            return is_positive_finite(x);
        case RULE_NONNEGATIVE:
            return is_nonnegative_finite(x);
        case RULE_UNIT_EFF:
            return is_unit_efficiency(x);
        default:
            return false;
    }
}

static const char *rule_description(ValidationRule rule) {
    switch (rule) {
        case RULE_POSITIVE:
            return "must be a finite number > 0";
        case RULE_NONNEGATIVE:
            return "must be a finite number >= 0";
        case RULE_UNIT_EFF:
            return "must be a finite number in (0, 1]";
        default:
            return "invalid value";
    }
}

static double read_cfg_double(const AircraftConfig *cfg, size_t offset) {
    double val = 0.0;
    memcpy(&val, (const char *)cfg + offset, sizeof(val));
    return val;
}

static void write_cfg_double(AircraftConfig *cfg, size_t offset, double val) {
    memcpy((char *)cfg + offset, &val, sizeof(val));
}

static void apply_field_value(AircraftConfig *cfg, const InputFieldSpec *spec, double val) {
    write_cfg_double(cfg, spec->offset, val);
    if (spec->sync_mtow) {
        cfg->mtow_kg = val;
    }
}

/* =========================================================================
 * Cruise & Takeoff Aerodynamics (matches legacy/aero.py)
 * ========================================================================= */

typedef struct {
    double weight_n;
    double drag_cruise_n;
    double p_useful_cruise_w;
    double p_shaft_cruise_w;
    double p_electric_cruise_kw;

    double v_stall_ms;
    double v_to_ms;
    double a_to_ms2;
    double f_net_to_n;
    double d_to_n;
    double f_to_n;
    double p_to_w;
    double p_electric_to_kw;
} AeroResults;

static AeroResults aero_compute(const AircraftConfig *cfg) {
    AeroResults res = {0};
    const double drivetrain_eff = config_drivetrain_eff(cfg);

    /* Steady level cruise */
    res.weight_n = cfg->m0_kg * cfg->g_ms2;
    res.drag_cruise_n = res.weight_n / cfg->lift_to_drag;
    res.p_useful_cruise_w = res.drag_cruise_n * cfg->v_cruise_ms;
    res.p_shaft_cruise_w = res.p_useful_cruise_w / cfg->propeller_eff;
    res.p_electric_cruise_kw =
        res.p_shaft_cruise_w / (cfg->motor_eff * cfg->electronics_eff) / 1000.0;

    /* Takeoff ground roll and liftoff point-mass power */
    res.v_stall_ms = sqrt((2.0 * res.weight_n) /
                          (cfg->rho_kg_m3 * cfg->wing_area_m2 * cfg->cl_max));
    res.v_to_ms = 1.2 * res.v_stall_ms;
    res.a_to_ms2 = (res.v_to_ms * res.v_to_ms) / (2.0 * cfg->takeoff_runway_m);
    res.f_net_to_n = cfg->mtow_kg * res.a_to_ms2;
    res.d_to_n = 0.5 * cfg->rho_kg_m3 * (res.v_to_ms * res.v_to_ms) *
                 cfg->wing_area_m2 * cfg->cd_to;
    res.f_to_n = res.f_net_to_n + res.d_to_n;
    res.p_to_w = res.f_to_n * res.v_to_ms;
    res.p_electric_to_kw = res.p_to_w / drivetrain_eff / 1000.0;

    return res;
}

/* =========================================================================
 * Time-Stepped Mission Fuel Integration (matches legacy/hydrogen.py)
 * ========================================================================= */

typedef enum {
    PHASE_ASCENT = 0,
    PHASE_CRUISE = 1,
    PHASE_DESCENT = 2,
    PHASE_COUNT = 3
} MissionPhase;

typedef struct {
    MissionPhase id;
    double fraction;
    double vertical_speed_ms;
} PhaseSpec;

typedef struct {
    double phase_h2_kg[PHASE_COUNT];
    double phase_max_power_kw[PHASE_COUNT];

    double total_h2_kg;
    double dm_h2_initial_kgh;
    double dm_h2_avg_kgh;
    double p_max_mission_kw;
    MissionPhase max_power_phase;

    double m_final_kg;
    double flight_time_h;
    double climb_time_s;
    double altitude_gain_m;
} HydrogenResults;

static const char *mission_phase_name(MissionPhase phase) {
    switch (phase) {
        case PHASE_ASCENT:
            return "Ascent";
        case PHASE_CRUISE:
            return "Cruise";
        case PHASE_DESCENT:
            return "Descent";
        default:
            return "Unknown";
    }
}

static HydrogenResults hydrogen_simulate(const AircraftConfig *cfg) {
    HydrogenResults res = {0};
    const double drivetrain_eff = config_drivetrain_eff(cfg);
    /* Preserve legacy positive sign unless fix_descent_sign is explicitly enabled. */
    const double descent_vz = cfg->fix_descent_sign ? -cfg->descent_rate_ms
                                                    : cfg->descent_rate_ms;

    const PhaseSpec phases[PHASE_COUNT] = {
        {PHASE_ASCENT, cfg->climb_fraction, cfg->climb_rate_ms},
        {PHASE_CRUISE, cfg->cruise_fraction, 0.0},
        {PHASE_DESCENT, cfg->descent_fraction, descent_vz},
    };

    double m_current = cfg->m0_kg;
    bool has_initial_rate = false;

    for (int i = 0; i < PHASE_COUNT; ++i) {
        const PhaseSpec *phase = &phases[i];
        const double distance_m = cfg->range_km * phase->fraction * 1000.0;
        const double duration_s = distance_m / cfg->v_cruise_ms;

        double elapsed_s = 0.0;
        double phase_h2 = 0.0;
        double phase_max_power = 0.0;

        while (elapsed_s < duration_s) {
            const double remaining_s = duration_s - elapsed_s;
            const double step_s = (remaining_s <= cfg->dt_s) ? remaining_s : cfg->dt_s;

            const double drag_n = (m_current * cfg->g_ms2) / cfg->lift_to_drag;
            double p_useful_w = drag_n * cfg->v_cruise_ms +
                                m_current * cfg->g_ms2 * phase->vertical_speed_ms;
            p_useful_w = fmax(0.0, p_useful_w);

            const double p_electric_kw =
                p_useful_w / (drivetrain_eff * 1000.0);
            const double dm_h2_kgh =
                p_electric_kw / (cfg->fuel_cell_eff * cfg->pci_h2_kwh_kg);

            if (!has_initial_rate) {
                res.dm_h2_initial_kgh = dm_h2_kgh;
                has_initial_rate = true;
            }

            if (p_electric_kw > res.p_max_mission_kw) {
                res.p_max_mission_kw = p_electric_kw;
                res.max_power_phase = phase->id;
            }
            phase_max_power = fmax(phase_max_power, p_electric_kw);

            const double consumed_kg = dm_h2_kgh * step_s / 3600.0;
            res.total_h2_kg += consumed_kg;
            phase_h2 += consumed_kg;
            m_current -= consumed_kg;

            elapsed_s = (remaining_s <= cfg->dt_s) ? duration_s : (elapsed_s + step_s);
        }

        res.phase_h2_kg[phase->id] = phase_h2;
        res.phase_max_power_kw[phase->id] = phase_max_power;
    }

    res.flight_time_h = (cfg->range_km * 1000.0) / (cfg->v_cruise_ms * 3600.0);
    res.dm_h2_avg_kgh = res.total_h2_kg / res.flight_time_h;
    res.m_final_kg = m_current;
    res.climb_time_s = (cfg->range_km * cfg->climb_fraction * 1000.0) / cfg->v_cruise_ms;
    res.altitude_gain_m = cfg->climb_rate_ms * res.climb_time_s;

    return res;
}

/* =========================================================================
 * PEMFC Stack Sizing (matches legacy/fuel_cell.py)
 * ========================================================================= */

typedef struct {
    double p_required_kw;
    double p_fuel_cell_kw;
    double m_fuel_cell_kg;
} FuelCellResults;

static FuelCellResults fuel_cell_size(const AircraftConfig *cfg,
                                      const AeroResults *aero,
                                      const HydrogenResults *mission) {
    FuelCellResults res = {0};

    res.p_required_kw = fmax(aero->p_electric_to_kw, mission->p_max_mission_kw);
    res.p_fuel_cell_kw = res.p_required_kw * cfg->power_margin;
    res.m_fuel_cell_kg = res.p_fuel_cell_kw / cfg->fuel_cell_power_density_kw_kg;

    return res;
}

/* =========================================================================
 * User Input Helpers (Interactive Prompts & CLI Argument Parsing)
 * ========================================================================= */

static void print_usage(const char *prog) {
    printf("Usage: %s [OPTIONS]\n"
           "Mode Options:\n"
           "  (no args)           Prompt interactively for flight, aero & efficiency inputs\n"
           "  -i, --interactive   Force interactive prompts even when combined with flags\n"
           "  --defaults, --batch Run non-interactively using default configuration\n"
           "  --fix-descent       Negate descent vertical speed during Descent phase\n"
           "  --test              Run built-in unit & parity self-tests\n"
           "  -h, --help          Show this help message\n"
           "\nConfiguration Overrides:\n",
           prog);

    for (size_t i = 0; i < INPUT_FIELD_COUNT; ++i) {
        const InputFieldSpec *spec = &INPUT_FIELDS[i];
        char flag_col[48];
        if (spec->alt_flag != NULL) {
            snprintf(flag_col, sizeof(flag_col), "%s, %s <val>",
                     spec->cli_flag, spec->alt_flag);
        } else {
            snprintf(flag_col, sizeof(flag_col), "%s <val>", spec->cli_flag);
        }
        printf("  %-22s  %s [%s]\n", flag_col, spec->label, spec->unit);
    }
}

static bool parse_double_str(const char *str, double *out) {
    char *end = NULL;
    const double val = strtod(str, &end);
    if (str[0] == '\0' || end == str || *end != '\0') {
        return false;
    }
    *out = val;
    return true;
}

static const InputFieldSpec *find_field_by_flag(const char *flag) {
    for (size_t i = 0; i < INPUT_FIELD_COUNT; ++i) {
        const InputFieldSpec *spec = &INPUT_FIELDS[i];
        if (strcmp(flag, spec->cli_flag) == 0 ||
            (spec->alt_flag != NULL && strcmp(flag, spec->alt_flag) == 0)) {
            return spec;
        }
    }
    return NULL;
}

static bool parse_args(int argc, const char * const *argv, AircraftConfig *cfg,
                       bool *show_help, bool *run_tests, bool *interactive,
                       FILE *err_stream) {
    *show_help = false;
    *run_tests = false;
    *interactive = (argc == 1);

    for (int i = 1; i < argc; ++i) {
        const char *arg = argv[i];
        if (strcmp(arg, "--help") == 0 || strcmp(arg, "-h") == 0) {
            *show_help = true;
            return true;
        }
        if (strcmp(arg, "--test") == 0) {
            *run_tests = true;
            return true;
        }
        if (strcmp(arg, "--interactive") == 0 || strcmp(arg, "-i") == 0) {
            *interactive = true;
            continue;
        }
        if (strcmp(arg, "--defaults") == 0 || strcmp(arg, "--batch") == 0) {
            *interactive = false;
            continue;
        }
        if (strcmp(arg, "--fix-descent") == 0) {
            cfg->fix_descent_sign = true;
            continue;
        }

        const InputFieldSpec *spec = find_field_by_flag(arg);
        if (spec == NULL) {
            if (err_stream != NULL) {
                fprintf(err_stream, "Error: unknown option '%s'\n", arg);
            }
            return false;
        }
        if (i + 1 >= argc) {
            if (err_stream != NULL) {
                fprintf(err_stream, "Error: missing value for %s\n", arg);
            }
            return false;
        }

        double val = 0.0;
        const char *raw = argv[++i];
        if (!parse_double_str(raw, &val) || !validate_rule(val, spec->rule)) {
            if (err_stream != NULL) {
                fprintf(err_stream, "Error: invalid value '%s' for %s (%s)\n",
                        raw, arg, rule_description(spec->rule));
            }
            return false;
        }
        apply_field_value(cfg, spec, val);
    }

    return true;
}

static char *trim_whitespace(char *s) {
    while (*s != '\0' && isspace((unsigned char)*s)) {
        ++s;
    }
    size_t len = strlen(s);
    while (len > 0 && isspace((unsigned char)s[len - 1])) {
        s[--len] = '\0';
    }
    return s;
}

static bool prompt_user_inputs(AircraftConfig *cfg) {
    char buf[256];

    printf("\n=== Aircraft & Mission Input Configuration (press Enter to keep default) ===\n");
    for (size_t i = 0; i < INPUT_FIELD_COUNT; ++i) {
        const InputFieldSpec *spec = &INPUT_FIELDS[i];
        if (!spec->prompt_in_ui) {
            continue;
        }

        const double current = read_cfg_double(cfg, spec->offset);
        for (;;) {
            printf("  %s [%s] (default %.6g): ", spec->label, spec->unit, current);
            fflush(stdout);

            if (fgets(buf, sizeof(buf), stdin) == NULL) {
                fprintf(stderr, "\nError: unexpected end of input while reading %s.\n",
                        spec->label);
                return false;
            }

            if (strchr(buf, '\n') == NULL && !feof(stdin)) {
                int ch = 0;
                while ((ch = getchar()) != '\n' && ch != EOF) {
                }
                printf("  Input too long. Please enter a shorter value (%s).\n",
                       rule_description(spec->rule));
                continue;
            }

            char *trimmed = trim_whitespace(buf);
            if (*trimmed == '\0') {
                break;
            }

            double val = 0.0;
            if (!parse_double_str(trimmed, &val) || !validate_rule(val, spec->rule)) {
                printf("  Invalid input '%s': %s.\n",
                       trimmed, rule_description(spec->rule));
                continue;
            }

            apply_field_value(cfg, spec, val);
            break;
        }
    }

    return true;
}

/* =========================================================================
 * Built-in Self-Tests (--test)
 * ========================================================================= */

#define ASSERT_TRUE(failures, cond)                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL %s:%d: assertion failed: %s\n",              \
                    __FILE__, __LINE__, #cond);                                \
            ++(failures);                                                      \
        }                                                                      \
    } while (0)

#define ASSERT_CLOSE(failures, actual, expected, tol)                          \
    do {                                                                       \
        const double _a = (actual);                                            \
        const double _e = (expected);                                          \
        const double _diff = fabs(_a - _e);                                    \
        if (!isfinite(_a) || _diff > (tol)) {                                  \
            fprintf(stderr,                                                    \
                    "FAIL %s:%d: %s = %.12f, expected %.12f (diff=%.3e)\n",    \
                    __FILE__, __LINE__, #actual, _a, _e, _diff);               \
            ++(failures);                                                      \
        }                                                                      \
    } while (0)

static int run_self_tests(void) {
    int failures = 0;

    /* 1. Config defaults & validation */
    AircraftConfig cfg = config_default();
    ASSERT_TRUE(failures, config_validate(&cfg));
    ASSERT_CLOSE(failures, config_drivetrain_eff(&cfg), 0.79135, 1e-12);
    ASSERT_TRUE(failures, !config_validate(NULL));

    AircraftConfig bad = cfg;
    bad.mtow_kg = 0.0;
    ASSERT_TRUE(failures, !config_validate(&bad));
    bad = cfg;
    bad.fuel_cell_eff = 1.2;
    ASSERT_TRUE(failures, !config_validate(&bad));
    bad = cfg;
    bad.range_km = NAN;
    ASSERT_TRUE(failures, !config_validate(&bad));

    /* 2. Baseline aerodynamics parity */
    const AeroResults aero = aero_compute(&cfg);
    ASSERT_CLOSE(failures, aero.weight_n, 84366.0, 1e-9);
    ASSERT_CLOSE(failures, aero.p_electric_cruise_kw, 789.7053558265412, 1e-11);
    ASSERT_CLOSE(failures, aero.v_to_ms, 51.772134286529656, 1e-11);
    ASSERT_CLOSE(failures, aero.p_electric_to_kw, 1141.2360605864126, 1e-11);

    /* 3. Baseline mission hydrogen parity & mass conservation */
    const HydrogenResults h2 = hydrogen_simulate(&cfg);
    ASSERT_CLOSE(failures, h2.phase_h2_kg[PHASE_ASCENT], 11.026943316205282, 1e-11);
    ASSERT_CLOSE(failures, h2.phase_h2_kg[PHASE_CRUISE], 52.47125906048971, 1e-11);
    ASSERT_CLOSE(failures, h2.phase_h2_kg[PHASE_DESCENT], 10.945525748962371, 1e-11);
    ASSERT_CLOSE(failures, h2.total_h2_kg, 74.44372812565727, 1e-11);
    ASSERT_CLOSE(failures, h2.p_max_mission_kw, 1322.7564710094564, 1e-11);
    ASSERT_TRUE(failures, h2.max_power_phase == PHASE_ASCENT);
    ASSERT_CLOSE(failures, cfg.m0_kg - h2.m_final_kg, h2.total_h2_kg, 1e-9);

    /* 4. PEMFC sizing baseline & takeoff-dominated regime */
    const FuelCellResults fc = fuel_cell_size(&cfg, &aero, &h2);
    ASSERT_CLOSE(failures, fc.p_fuel_cell_kw, 1521.1699416608747, 1e-10);
    ASSERT_CLOSE(failures, fc.m_fuel_cell_kg, 2173.0999166583924, 1e-10);

    cfg.takeoff_runway_m = 300.0;
    const AeroResults aero_short = aero_compute(&cfg);
    const FuelCellResults fc_short = fuel_cell_size(&cfg, &aero_short, &h2);
    ASSERT_TRUE(failures, aero_short.p_electric_to_kw > h2.p_max_mission_kw);
    ASSERT_CLOSE(failures, fc_short.p_required_kw, aero_short.p_electric_to_kw, 1e-9);

    /* 5. Corrected descent sign & negative power clamping */
    cfg = config_default();
    cfg.fix_descent_sign = true;
    const HydrogenResults fixed = hydrogen_simulate(&cfg);
    ASSERT_TRUE(failures, fixed.phase_h2_kg[PHASE_DESCENT] < fixed.phase_h2_kg[PHASE_ASCENT]);
    ASSERT_CLOSE(failures, cfg.m0_kg - fixed.m_final_kg, fixed.total_h2_kg, 1e-9);

    cfg.descent_rate_ms = 20.0;
    const HydrogenResults steep = hydrogen_simulate(&cfg);
    ASSERT_CLOSE(failures, steep.phase_h2_kg[PHASE_DESCENT], 0.0, 1e-12);

    /* 6. Non-integer dt and range termination */
    cfg = config_default();
    cfg.dt_s = 0.7;
    cfg.range_km = 123.45;
    const HydrogenResults frac = hydrogen_simulate(&cfg);
    ASSERT_CLOSE(failures, cfg.m0_kg - frac.m_final_kg, frac.total_h2_kg, 1e-9);

    /* 7. Field validation rules */
    ASSERT_TRUE(failures, validate_rule(0.0, RULE_NONNEGATIVE));
    ASSERT_TRUE(failures, !validate_rule(0.0, RULE_POSITIVE));
    ASSERT_TRUE(failures, !validate_rule(0.0, RULE_UNIT_EFF));
    ASSERT_TRUE(failures, validate_rule(1.0, RULE_UNIT_EFF));
    ASSERT_TRUE(failures, !validate_rule(1.0001, RULE_UNIT_EFF));
    ASSERT_TRUE(failures, !validate_rule(-0.1, RULE_NONNEGATIVE));
    ASSERT_TRUE(failures, !validate_rule(NAN, RULE_POSITIVE));
    ASSERT_TRUE(failures, !validate_rule(INFINITY, RULE_UNIT_EFF));

    /* 8. CLI flag parsing for all user-configurable variables */
    {
        const char *argv_ok[] = {
            "pemfc_sim", "--range-km", "650", "--v-cruise", "110",
            "--rho", "1.112", "--mass", "9200", "--cl-max", "2.2",
            "--cd-to", "0.045", "--ld", "15.0", "--prop-eff", "0.88",
            "--motor-eff", "0.96", "--elec-eff", "0.99", "--fc-eff", "0.55",
            "-i", "--fix-descent"
        };
        AircraftConfig parsed = config_default();
        bool help = false, tests = false, inter = false;
        ASSERT_TRUE(failures, parse_args(25, argv_ok, &parsed, &help, &tests, &inter, stderr));
        ASSERT_TRUE(failures, !help && !tests && inter && parsed.fix_descent_sign);
        ASSERT_CLOSE(failures, parsed.range_km, 650.0, 1e-12);
        ASSERT_CLOSE(failures, parsed.v_cruise_ms, 110.0, 1e-12);
        ASSERT_CLOSE(failures, parsed.rho_kg_m3, 1.112, 1e-12);
        ASSERT_CLOSE(failures, parsed.mtow_kg, 9200.0, 1e-12);
        ASSERT_CLOSE(failures, parsed.m0_kg, 9200.0, 1e-12);
        ASSERT_CLOSE(failures, parsed.cl_max, 2.2, 1e-12);
        ASSERT_CLOSE(failures, parsed.cd_to, 0.045, 1e-12);
        ASSERT_CLOSE(failures, parsed.lift_to_drag, 15.0, 1e-12);
        ASSERT_CLOSE(failures, parsed.propeller_eff, 0.88, 1e-12);
        ASSERT_CLOSE(failures, parsed.motor_eff, 0.96, 1e-12);
        ASSERT_CLOSE(failures, parsed.electronics_eff, 0.99, 1e-12);
        ASSERT_CLOSE(failures, parsed.fuel_cell_eff, 0.55, 1e-12);
        ASSERT_TRUE(failures, config_validate(&parsed));

        /* Custom inputs react monotonically and preserve mass conservation */
        const AeroResults aero_custom = aero_compute(&parsed);
        const HydrogenResults h2_custom = hydrogen_simulate(&parsed);
        ASSERT_TRUE(failures, aero_custom.p_electric_cruise_kw > 0.0);
        ASSERT_CLOSE(failures, parsed.m0_kg - h2_custom.m_final_kg, h2_custom.total_h2_kg, 1e-9);

        AircraftConfig base = config_default();
        base.fuel_cell_eff = 0.60;
        const HydrogenResults h2_high_eff = hydrogen_simulate(&base);
        ASSERT_TRUE(failures, h2_high_eff.total_h2_kg < h2.total_h2_kg);

        /* Zero-arg defaults to interactive; --defaults disables prompts */
        const char *argv_zero[] = {"pemfc_sim"};
        parsed = config_default();
        ASSERT_TRUE(failures, parse_args(1, argv_zero, &parsed, &help, &tests, &inter, stderr));
        ASSERT_TRUE(failures, !help && !tests && inter);

        const char *argv_def[] = {"pemfc_sim", "--defaults"};
        ASSERT_TRUE(failures, parse_args(2, argv_def, &parsed, &help, &tests, &inter, stderr));
        ASSERT_TRUE(failures, !help && !tests && !inter);

        /* Separate --m0 overrides m0_kg without overwriting mtow_kg */
        const char *argv_m0[] = {"pemfc_sim", "--mtow", "9000", "--m0", "8500"};
        parsed = config_default();
        ASSERT_TRUE(failures, parse_args(5, argv_m0, &parsed, &help, &tests, &inter, stderr));
        ASSERT_CLOSE(failures, parsed.mtow_kg, 9000.0, 1e-12);
        ASSERT_CLOSE(failures, parsed.m0_kg, 8500.0, 1e-12);

        /* Reject invalid efficiency & unknown options */
        const char *argv_bad_eff[] = {"pemfc_sim", "--fc-eff", "1.2"};
        ASSERT_TRUE(failures, !parse_args(3, argv_bad_eff, &parsed, &help, &tests, &inter, NULL));
        const char *argv_zero_eff[] = {"pemfc_sim", "--prop-eff", "0"};
        ASSERT_TRUE(failures, !parse_args(3, argv_zero_eff, &parsed, &help, &tests, &inter, NULL));
        const char *argv_bad_flag[] = {"pemfc_sim", "--bogus", "1"};
        ASSERT_TRUE(failures, !parse_args(3, argv_bad_flag, &parsed, &help, &tests, &inter, NULL));
    }

    if (failures != 0) {
        fprintf(stderr, "Self-tests failed (%d failure(s)).\n", failures);
        return 1;
    }

    printf("All C self-tests passed.\n");
    return 0;
}

/* =========================================================================
 * Main Simulation Runner
 * ========================================================================= */

static bool launched_in_own_console(void) {
#ifdef _WIN32
    if (!_isatty(_fileno(stdin)) || !_isatty(_fileno(stdout))) {
        return false;
    }
    DWORD pids[2] = {0, 0};
    return GetConsoleProcessList(pids, 2) == 1;
#else
    return false;
#endif
}

static void wait_if_own_console(bool own_console) {
    if (!own_console || feof(stdin)) {
        return;
    }
    printf("\nPress Enter to exit...");
    fflush(stdout);
    int ch = 0;
    while ((ch = getchar()) != '\n' && ch != EOF) {
    }
}

int main(int argc, char **argv) {
    AircraftConfig cfg = config_default();
    bool show_help = false;
    bool run_tests = false;
    bool interactive = false;
    const bool own_console = launched_in_own_console();

    if (!parse_args(argc, (const char * const *)argv, &cfg,
                    &show_help, &run_tests, &interactive, stderr)) {
        print_usage(argv[0]);
        wait_if_own_console(own_console);
        return 1;
    }
    if (show_help) {
        print_usage(argv[0]);
        wait_if_own_console(own_console);
        return 0;
    }
    if (run_tests) {
        const int rc = run_self_tests();
        wait_if_own_console(own_console);
        return rc;
    }
    if (interactive && !prompt_user_inputs(&cfg)) {
        wait_if_own_console(own_console);
        return 1;
    }
    if (!config_validate(&cfg)) {
        fprintf(stderr, "Error: invalid configuration parameters.\n");
        wait_if_own_console(own_console);
        return 1;
    }

    const AeroResults aero = aero_compute(&cfg);
    const HydrogenResults mission = hydrogen_simulate(&cfg);
    const FuelCellResults fc = fuel_cell_size(&cfg, &aero, &mission);

    printf("\n========== MISSION ==========\n");
    printf("Distance: %.1f km\n", cfg.range_km);
    printf("Cruise speed: %.1f m/s\n", cfg.v_cruise_ms);
    printf("Take Off speed: %.15f m/s\n", aero.v_to_ms);
    printf("Flight elapsed time: %.3f h\n", mission.flight_time_h);

    printf("\n========== HYDROGEN ==========\n");
    for (int p = 0; p < PHASE_COUNT; ++p) {
        const MissionPhase phase = (MissionPhase)p;
        printf("%s: %.3f kg\n", mission_phase_name(phase), mission.phase_h2_kg[phase]);
    }
    printf("Total consumption: %.3f kg\n", mission.total_h2_kg);
    printf("Initial consumption rate: %.3f kg/h\n", mission.dm_h2_initial_kgh);
    printf("Average Consumption rate: %.3f kg/h\n", mission.dm_h2_avg_kgh);

    printf("\n========== MASS ==========\n");
    printf("Initial mass: %.1f kg\n", cfg.m0_kg);
    printf("Final mass: %.3f kg\n", mission.m_final_kg);
    printf("Altitude gained: %.1f m\n", mission.altitude_gain_m);

    printf("\n========== POWER ==========\n");
    printf("Cruise electric power: %.2f kW\n", aero.p_electric_cruise_kw);
    printf("Take off electric power: %.2f kW\n", aero.p_electric_to_kw);
    printf("Mission max power: %.2f kW\n", mission.p_max_mission_kw);
    printf("Max power phase: %s\n", mission_phase_name(mission.max_power_phase));

    printf("\n========== PEMFC ==========\n");
    printf("Nominal power: %.2f kW\n", fc.p_fuel_cell_kw);
    printf("Estimated mass: %.2f kg\n", fc.m_fuel_cell_kg);
    fflush(stdout);

    wait_if_own_console(own_console);
    return 0;
}
