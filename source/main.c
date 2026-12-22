#include "fsl_device_registers.h"
#include "board.h"
#include "app.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "hbridge.h"
#include "fsl_common.h"
#include "fsl_gpio.h"
#include <stdint.h>

/* Stari din switch-uri (read_states) */
#define STATE_EXPLORE              0b00U   /* 0x0: explorare + memorare buffer */
#define STATE_MINIMIZE             0b01U   /* 0x1: baza minimizare / mod solve */
#define STATE_SOLVE_TOGGLE_BIT     0b10U   /* bitul 2 din 0b11: toggle START/STOP solve */
#define STATE_SOLVE                0b11U   /* 0x3: 0b01 | 0b10 */
#define STATE_DEBOUNCE_TICKS       10U     /* 50 ms confirmare schimbare state */
#define SOLVE_START_DELAY_MS       1000U   /* pauza inainte sa plece la toggle solve (pune 0U daca nu vrei) */

#define PATH_MAX_LEN               128U    /* lungimea maxima a buffer-ului */
#define NUM_SENSORS                8U

#define BASE_SPEED                 35      /* viteza de baza (curbe usoare, aliniere) */
#define SCAN_SPEED                 24      /* viteza redusa pt traversarea barei si confirmarea END */
#define CURVE_MIN_SPEED            28      /* viteza minima in curbe stranse */
#define CURVE_SLOW_GAIN            0.14f   /* cat scade viteza proportional cu eroarea in curba */
#define STRAIGHT_SPEED             45      /* viteza maxima pe linie dreapta in explore (0b00) */
#define SOLVE_STRAIGHT_SPEED       45      /* viteza pe linie dreapta in solve (pune 35 fara boost sau 50 fast) */
#define STRAIGHT_DELAY_TICKS       14U     /* 70 ms centrat pe linie inainte sa accelereze */
#define STRAIGHT_RAMP_UP_STEP      1       /* crestere lina (+1 la 5 ms) */
#define SPEED_RAMP_DOWN_STEP       2       /* scadere lina in curbe (-2 la 5 ms) */
#define FAST_INERTIA_TICKS         20U     /* 100 ms memorie ca a venit din boost */

/* Frana activa proportionala la intrarea in intersectie (DOAR cand a venit din boost) */
#define ENTRY_REV_BRAKE_SPEED     -25      /* impuls invers usor pt a taia inertia */
#define ENTRY_REV_BASE_MS          4U      /* durata = (peak_speed - BASE_SPEED) + 4 ms */
#define ENTRY_REV_MAX_MS           20U     /* limita maxima ca sa nu dea niciodata inapoi */
#define ENTRY_BRAKE_HOLD_MS        20U     /* stabilizare cu frana pasiva dupa puls */
#define ENTRY_SAMPLE_MS            2U      /* citire senzori in timpul franarii */

/* Oprire ferma la END */
#define STOP_REV_SPEED            -30      /* puls scurt invers pt inghetare in careu */
#define STOP_REV_MS                18U     /* 12..25 ms: opreste instant fara sa iasa din careu */

#define MAX_SPEED                  100
#define MIN_SPEED                 -100

/* Viteze separate pe roata care merge inainte vs inapoi la pivotare */
#define TURN_SPEED_FWD             32
#define TURN_SPEED_REV             32
#define UTURN_SPEED_FWD            30
#define UTURN_SPEED_REV            30

#define PIVOT_BREAKAWAY_MS         25U     /* impuls scurt ca sa plece ambele roti din repaus */
#define PIVOT_BREAKAWAY_SPEED      42
#define BRAKE_SETTLE_MS            60U     /* oprire completa inainte/dupa pivotare */
#define TURN_POLL_MS               2U      /* citire rapida in timpul rotirii */

/* PD filtrat pentru 8 senzori (-60..+60) */
#define KP                         1.15f
#define KI                         0.0f
#define KD                         3.00f
#define ERR_FILTER_ALPHA           0.70f   /* raspuns rapid la devieri */
#define DERIV_FILTER_ALPHA         0.35f   /* elimina impulsurile bruste de 5 ms din D */
#define MAX_INTEGRAL               500

#define LOOP_MS                    5U

/* Detectare bloc negru solid END (contorizat atat in frana cat si in scanare) */
#define END_MIN_SENSORS            5U      /* 5..8 senzori negri (prinde si intrari oblice) */
#define END_SOLID_MS               130U    /* 130 ms negru continuu = STOP in careu */
#define END_MISS_ALLOW_MS          20U     /* tolereaza mici reflexii/imbinari */

/* Detectare intersectii si viraje la 90 grade */
#define INTER_CONFIRM_TICKS        2U      /* 10 ms debounce cand vine drept */
#define CURVE_INTER_CONFIRM_TICKS  3U      /* 15 ms debounce in curba */
#define CURVE_ERR_THRESHOLD        20.0f   /* prag eroare filtrata peste care e in curba */
#define BAR_CLEAR_TICKS            2U      /* 10 ms confirmare iesire de pe bara */
#define NON_END_MAX_BAR_TICKS      40U     /* max 200 ms traversare la SCAN_SPEED cand NU e END */
#define MAX_BAR_TICKS              ((END_SOLID_MS / LOOP_MS) + 40U)
#define FWD_CHECK_TICKS            8U      /* 40 ms la SCAN_SPEED pt verificare "fata" */
#define FWD_ALIGN_TICKS            42U     /* 210 ms la BASE_SPEED ca rotile sa ajunga pe centru */
#define FWD_ALIGN_TICKS_FAST       36U     /* 180 ms cand a venit din boost */
#define TURN_KICK_MS               100U    /* rotire minima la 90 grade */
#define TURN_TIMEOUT_MS            1500U   /* limita de siguranta pt 90 grade */
#define TURN_COOLDOWN_TICKS        9U      /* 45 ms pauza dupa viraj (scurt pt curbe S) */
#define STRAIGHT_COOLDOWN_TICKS    12U     /* 60 ms pauza dupa trecere drept prin intersectie */

/* Detectare deadend */
#define DEADEND_CONFIRM_TICKS      25U     /* 125 ms alb cand vine drept = deadend */
#define DEADEND_LOST_TICKS         55U     /* 275 ms alb cand a iesit oblic = lasa PD-ul sa recupereze */
#define UTURN_FWD_TICKS            20U     /* 100 ms avans inainte de U-turn */
#define DEADEND_REARM_TICKS        8U      /* 40 ms solid pe linie (dupa cooldown) pt re-armare U-turn */
#define UTURN_KICK_MS              100U    /* rotire minima la 180 grade */
#define UTURN_TIMEOUT_MS           2800U   /* limita de siguranta pt 180 grade */

typedef enum
{
    MOVE_F = 0U,   /* Forward (drept) */
    MOVE_R = 1U,   /* Right (dreapta) */
    MOVE_U = 2U,   /* U-turn (180 grade) */
    MOVE_L = 3U    /* Left (stanga) */
} move_t;

/* S10 (dreapta, -) ... S17 (stanga, +) */
static const int16_t SENSOR_WEIGHTS[NUM_SENSORS] = {-60, -40, -22, -8, 8, 22, 40, 60};
static int16_t last_error = 0;
static int16_t last_line_error = 0;
static int32_t integral = 0;
static float filtered_error = 0.0f;
static float filtered_deriv = 0.0f;

static uint8_t confirm_ticks = 0U;
static uint8_t turn_cooldown = 0U;
static uint16_t white_ticks = 0U;
static uint8_t line_seen_ticks = 0U;
static uint8_t deadend_armed = 0U;

static uint16_t straight_ticks = 0U;
static int16_t current_speed = BASE_SPEED;
static int16_t peak_speed = BASE_SPEED;
static uint8_t fast_inertia_ticks = 0U;

/* Buffer traseu si stare minimizare / solve toggle */
static move_t path_buf[PATH_MAX_LEN];
static uint16_t path_len = 0U;
static uint16_t solve_idx = 0U;
static uint8_t path_minimized = 0U;
static uint8_t solve_running = 0U;
static uint8_t solve_toggle_ref = 0U;

/* Debounce pt switch-urile de state */
static uint8_t stable_state = 0xFFU;
static uint8_t candidate_state = 0xFFU;
static uint8_t state_debounce_ticks = 0U;

static inline float abs_f(float x)
{
    return (x < 0.0f) ? -x : x;
}

static inline void reset_straight_boost(void)
{
    straight_ticks = 0U;
    current_speed = BASE_SPEED;
}

static inline void reset_pid(int16_t init_error)
{
    last_error = init_error;
    filtered_error = (float)init_error;
    filtered_deriv = 0.0f;
    integral = 0;
}

static void reset_motion_state(void)
{
    reset_straight_boost();
    peak_speed = BASE_SPEED;
    fast_inertia_ticks = 0U;
    confirm_ticks = 0U;
    turn_cooldown = 0U;
    white_ticks = 0U;
    line_seen_ticks = 0U;
    deadend_armed = 0U;
    last_line_error = 0;
    reset_pid(0);
}

static void record_move(move_t move)
{
    if (path_len < PATH_MAX_LEN)
    {
        path_buf[path_len++] = move;
    }
}

/* Minimizeaza buffer-ul eliminand secventele cu MOVE_U (aritmetica mod 4):
 * R U L -> U | R U F -> L | L U R -> U | F U R -> L | F U F -> U | R U R -> F */
static void minimize_path(void)
{
    uint16_t out = 0U;

    for (uint16_t i = 0U; i < path_len; i++)
    {
        path_buf[out++] = path_buf[i];

        while (out >= 3U && path_buf[out - 2U] == MOVE_U)
        {
            uint8_t combined = ((uint8_t)path_buf[out - 3U] + 2U + (uint8_t)path_buf[out - 1U]) & 3U;
            path_buf[out - 3U] = (move_t)combined;
            out -= 2U;
        }
    }

    path_len = out;
}

static inline void delay_ms_blocking(uint32_t ms)
{
    SDK_DelayAtLeastUs(ms * 1000U, SystemCoreClock);
}

static int16_t clamp(int32_t val, int16_t min_v, int16_t max_v)
{
    if (val > max_v) return max_v;
    if (val < min_v) return min_v;
    return (int16_t)val;
}

static uint8_t count_bits(uint8_t s)
{
    uint8_t c = 0U;
    for (uint8_t i = 0U; i < NUM_SENSORS; i++)
    {
        if (s & (1U << i)) c++;
    }
    return c;
}

static inline uint8_t raw_S10(void)
{
    return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN);
}

static inline uint8_t raw_S11(void)
{
    return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN);
}

static inline uint8_t raw_S12(void)
{
    return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN);
}

static inline uint8_t raw_S13(void)
{
    return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN);
}

static inline uint8_t raw_S14(void)
{
    return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN);
}

static inline uint8_t raw_S15(void)
{
    return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN);
}

static inline uint8_t raw_S16(void)
{
    return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN);
}

static inline uint8_t raw_S17(void)
{
    return (uint8_t)GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN);
}

/* bit7 = S17 (stanga) ... bit4,3 = S14,S13 (centru) ... bit0 = S10 (dreapta) */
static uint8_t read_sensors(void)
{
    uint8_t s = 0U;

    if (raw_S10()) s |= (1U << 0);
    if (raw_S11()) s |= (1U << 1);
    if (raw_S12()) s |= (1U << 2);
    if (raw_S13()) s |= (1U << 3);
    if (raw_S14()) s |= (1U << 4);
    if (raw_S15()) s |= (1U << 5);
    if (raw_S16()) s |= (1U << 6);
    if (raw_S17()) s |= (1U << 7);

    return s;
}

static uint8_t read_states(void)
{
    uint8_t state = 0U;
    state |= (uint8_t)(GPIO_PinRead(GPIO2, 5U) << 1) |
             (uint8_t)(GPIO_PinRead(GPIO2, 2U) << 0);
    return state;
}

static uint8_t read_states_debounced(void)
{
    uint8_t raw = read_states();

    if (raw == stable_state)
    {
        candidate_state = raw;
        state_debounce_ticks = 0U;
    }
    else if (raw == candidate_state)
    {
        if (++state_debounce_ticks >= STATE_DEBOUNCE_TICKS)
        {
            stable_state = raw;
            state_debounce_ticks = 0U;
        }
    }
    else
    {
        candidate_state = raw;
        state_debounce_ticks = 1U;
    }

    return stable_state;
}

/* Verificari pe jumatatile de 4 senzori (S10..S13 = dreapta, S14..S17 = stanga) */
static inline uint8_t is_right(uint8_t s)
{
    return (s & 0b00001111U) == 0b00001111U;
}

static inline uint8_t is_left(uint8_t s)
{
    return (s & 0b11110000U) == 0b11110000U;
}

static inline uint8_t is_all_black(uint8_t s)
{
    return count_bits(s) >= END_MIN_SENSORS;
}

/* In timpul traversarii barei prinde si bratul opus (3 senzori exteriori) daca a intrat oblic */
static inline void update_branches(uint8_t s, uint8_t *has_left, uint8_t *has_right)
{
    if (is_right(s) || (s & 0b00000111U) == 0b00000111U) *has_right = 1U;
    if (is_left(s)  || (s & 0b11100000U) == 0b11100000U) *has_left  = 1U;
    if (count_bits(s) >= 6U)
    {
        *has_left  = 1U;
        *has_right = 1U;
    }
}

static int16_t get_error(uint8_t sensors)
{
    int32_t sum = 0;
    int32_t count = 0;

    for (uint8_t i = 0U; i < NUM_SENSORS; i++)
    {
        if (sensors & (1U << i))
        {
            sum += SENSOR_WEIGHTS[i];
            count++;
        }
    }

    if (count == 0)
    {
        return (last_error >= 0) ? 60 : -60;
    }

    return (int16_t)(sum / count);
}

static int32_t calculate_correction(int16_t error)
{
    integral += error;
    if (integral > MAX_INTEGRAL) integral = MAX_INTEGRAL;
    if (integral < -MAX_INTEGRAL) integral = -MAX_INTEGRAL;

    float prev_filtered = filtered_error;
    filtered_error = ERR_FILTER_ALPHA * (float)error + (1.0f - ERR_FILTER_ALPHA) * filtered_error;

    float raw_deriv = filtered_error - prev_filtered;
    filtered_deriv = DERIV_FILTER_ALPHA * raw_deriv + (1.0f - DERIV_FILTER_ALPHA) * filtered_deriv;

    last_error = error;

    return (int32_t)(KP * filtered_error + KI * (float)integral + KD * filtered_deriv);
}

/* Opreste ferm in careul END:
 * - dupa Explore (0b00): asteapta trecerea in 0b01 (sau 0b11), apoi revine in main() pt minimizare
 * - dupa Solve: opreste automat si asteapta urmatorul toggle pe bitul 2 (0b01 <-> 0b11) */
static void stop_and_wait_after_end(uint8_t solve_mode)
{
    if (STOP_REV_MS > 0U)
    {
        HbridgeSpeed(&g_hbridge, STOP_REV_SPEED, STOP_REV_SPEED);
        delay_ms_blocking(STOP_REV_MS);
    }
    HbridgeBrake(&g_hbridge);
    delay_ms_blocking(300U);
    HbridgeSpeed(&g_hbridge, 0, 0);

    if (solve_mode)
    {
        solve_running = 0U;
        reset_motion_state();
        return;
    }

    uint8_t stable = 0U;
    uint8_t target = 0xFFU;
    while (1)
    {
        uint8_t st = read_states();
        uint8_t ready = (st == STATE_MINIMIZE || st == STATE_SOLVE) ? 1U : 0U;

        if (ready && st == target)
        {
            if (++stable >= STATE_DEBOUNCE_TICKS)
            {
                stable_state = st;
                candidate_state = st;
                state_debounce_ticks = 0U;
                break;
            }
        }
        else if (ready)
        {
            target = st;
            stable = 1U;
        }
        else
        {
            stable = 0U;
        }
        delay_ms_blocking(LOOP_MS);
    }

    reset_motion_state();
}

static void drive_forward_ticks(uint16_t ticks)
{
    if (ticks == 0U)
    {
        return;
    }
    HbridgeSpeed(&g_hbridge, BASE_SPEED, BASE_SPEED);
    for (uint16_t i = 0U; i < ticks; i++)
    {
        delay_ms_blocking(LOOP_MS);
    }
}

/* Pe cablajul acestui sasiu, canalele HbridgeSpeed sunt (motor_dreapta, motor_stanga) */
static void turn_in_place(int16_t speedR, int16_t speedL, uint16_t kick_ms, uint16_t timeout_ms)
{
    HbridgeBrake(&g_hbridge);
    delay_ms_blocking(BRAKE_SETTLE_MS);

    int16_t kickR = (speedR >= 0) ? PIVOT_BREAKAWAY_SPEED : -PIVOT_BREAKAWAY_SPEED;
    int16_t kickL = (speedL >= 0) ? PIVOT_BREAKAWAY_SPEED : -PIVOT_BREAKAWAY_SPEED;
    HbridgeSpeed(&g_hbridge, kickR, kickL);
    delay_ms_blocking(PIVOT_BREAKAWAY_MS);

    HbridgeSpeed(&g_hbridge, speedR, speedL);
    if (kick_ms > PIVOT_BREAKAWAY_MS)
    {
        delay_ms_blocking(kick_ms - PIVOT_BREAKAWAY_MS);
    }

    /* Asteapta sa iasa de pe linia veche (S13, S14 = bitii 3, 4) */
    uint16_t elapsed_ms = 0U;
    while (elapsed_ms < timeout_ms)
    {
        if ((read_sensors() & 0b00011000U) == 0U)
        {
            break;
        }
        delay_ms_blocking(TURN_POLL_MS);
        elapsed_ms += TURN_POLL_MS;
    }

    /* Continua rotirea pana prinde linia noua pe S13/S14 */
    while (elapsed_ms < timeout_ms)
    {
        if ((read_sensors() & 0b00011000U) != 0U)
        {
            break;
        }
        delay_ms_blocking(TURN_POLL_MS);
        elapsed_ms += TURN_POLL_MS;
    }

    HbridgeBrake(&g_hbridge);
    delay_ms_blocking(BRAKE_SETTLE_MS);
}

static void turn_right_90(uint16_t align_ticks)
{
    drive_forward_ticks(align_ticks);
    turn_in_place(-TURN_SPEED_REV, TURN_SPEED_FWD, TURN_KICK_MS, TURN_TIMEOUT_MS);
}

static void turn_left_90(uint16_t align_ticks)
{
    drive_forward_ticks(align_ticks);
    turn_in_place(TURN_SPEED_FWD, -TURN_SPEED_REV, TURN_KICK_MS, TURN_TIMEOUT_MS);
}

static void turn_around_180(void)
{
    drive_forward_ticks(UTURN_FWD_TICKS);
    turn_in_place(UTURN_SPEED_FWD, -UTURN_SPEED_REV, UTURN_KICK_MS, UTURN_TIMEOUT_MS);
}

/* Returneaza 1 daca a tratat o intersectie / colt / END */
static uint8_t handle_intersection_or_end(uint8_t s, uint8_t solve_mode)
{
    uint8_t allow_turn = 1U;
    uint8_t all_now    = is_all_black(s);
    uint8_t right_now  = is_right(s);
    uint8_t left_now   = is_left(s);

    if (turn_cooldown > 0U)
    {
        turn_cooldown--;
        if (!all_now)
        {
            confirm_ticks = 0U;
            return 0U;
        }
        allow_turn = 0U;
    }

    if (!(left_now || right_now || all_now))
    {
        confirm_ticks = 0U;
        return 0U;
    }

    uint8_t in_curve     = (abs_f(filtered_error) > CURVE_ERR_THRESHOLD);
    int16_t speed_excess = (peak_speed > BASE_SPEED) ? (peak_speed - BASE_SPEED) : 0;
    uint8_t had_momentum = ((speed_excess > 0) || (fast_inertia_ticks > 0U)) && !in_curve;

    if (had_momentum)
    {
        if (!all_now)
        {
            delay_ms_blocking(2U);
            uint8_t s2 = read_sensors();
            if (!(is_left(s2) || is_right(s2) || is_all_black(s2)))
            {
                confirm_ticks = 0U;
                return 0U;
            }
            s         = s2;
            right_now = is_right(s);
            left_now  = is_left(s);
            all_now   = is_all_black(s);
        }
        confirm_ticks = 0U;
    }
    else
    {
        uint8_t needed_ticks = in_curve ? CURVE_INTER_CONFIRM_TICKS : INTER_CONFIRM_TICKS;
        if (!all_now && ++confirm_ticks < needed_ticks)
        {
            return 0U;
        }
        confirm_ticks = 0U;
    }

    reset_straight_boost();
    peak_speed = BASE_SPEED;
    fast_inertia_ticks = 0U;

    uint8_t has_right   = right_now;
    uint8_t has_left    = left_now;
    uint16_t wide_ms    = all_now ? LOOP_MS : 0U;
    uint16_t miss_ms    = 0U;
    uint8_t clear_ticks = 0U;
    uint16_t bar_ticks  = 0U;

    update_branches(s, &has_left, &has_right);

    /* 1a. Frana activa proportionala cu viteza (contorizeaza si wide_ms pt END) */
    if (had_momentum && speed_excess > 0)
    {
        uint16_t rev_ms = (uint16_t)(speed_excess + (int16_t)ENTRY_REV_BASE_MS);
        if (rev_ms > ENTRY_REV_MAX_MS)
        {
            rev_ms = ENTRY_REV_MAX_MS;
        }

        HbridgeSpeed(&g_hbridge, ENTRY_REV_BRAKE_SPEED, ENTRY_REV_BRAKE_SPEED);
        for (uint16_t t = 0U; t < rev_ms; t += ENTRY_SAMPLE_MS)
        {
            delay_ms_blocking(ENTRY_SAMPLE_MS);
            s = read_sensors();
            update_branches(s, &has_left, &has_right);

            if (is_all_black(s))
            {
                miss_ms = 0U;
                wide_ms += ENTRY_SAMPLE_MS;
                if (wide_ms >= END_SOLID_MS)
                {
                    stop_and_wait_after_end(solve_mode);
                    return 1U;
                }
            }
            else if (wide_ms > 0U)
            {
                miss_ms += ENTRY_SAMPLE_MS;
                if (miss_ms >= END_MISS_ALLOW_MS)
                {
                    wide_ms = 0U;
                    miss_ms = 0U;
                }
            }
        }

        HbridgeBrake(&g_hbridge);
        for (uint16_t t = 0U; t < ENTRY_BRAKE_HOLD_MS; t += ENTRY_SAMPLE_MS)
        {
            delay_ms_blocking(ENTRY_SAMPLE_MS);
            s = read_sensors();
            update_branches(s, &has_left, &has_right);

            if (is_all_black(s))
            {
                miss_ms = 0U;
                wide_ms += ENTRY_SAMPLE_MS;
                if (wide_ms >= END_SOLID_MS)
                {
                    stop_and_wait_after_end(solve_mode);
                    return 1U;
                }
            }
            else if (wide_ms > 0U)
            {
                miss_ms += ENTRY_SAMPLE_MS;
                if (miss_ms >= END_MISS_ALLOW_MS)
                {
                    wide_ms = 0U;
                    miss_ms = 0U;
                }
            }
        }
    }

    /* 1b. Traversare lenta la SCAN_SPEED (24) continuand contorizarea END */
    HbridgeSpeed(&g_hbridge, SCAN_SPEED, SCAN_SPEED);

    while (bar_ticks < MAX_BAR_TICKS)
    {
        delay_ms_blocking(LOOP_MS);
        bar_ticks++;

        s = read_sensors();
        right_now = is_right(s);
        left_now  = is_left(s);
        all_now   = is_all_black(s);

        update_branches(s, &has_left, &has_right);

        if (all_now)
        {
            miss_ms = 0U;
            wide_ms += LOOP_MS;
            if (wide_ms >= END_SOLID_MS)
            {
                stop_and_wait_after_end(solve_mode);
                return 1U;
            }
        }
        else if (wide_ms > 0U)
        {
            miss_ms += LOOP_MS;
            if (miss_ms >= END_MISS_ALLOW_MS)
            {
                wide_ms = 0U;
                miss_ms = 0U;
                if (!left_now && !right_now && count_bits(s) <= 3U)
                {
                    break;
                }
            }
        }

        if (wide_ms == 0U && bar_ticks >= NON_END_MAX_BAR_TICKS)
        {
            break;
        }

        if (!left_now && !right_now && !all_now && count_bits(s) <= 3U)
        {
            if (wide_ms == 0U && ++clear_ticks >= BAR_CLEAR_TICKS)
            {
                break;
            }
        }
        else
        {
            clear_ticks = 0U;
        }
    }

    if (!allow_turn || (!has_left && !has_right))
    {
        if (s != 0U)
        {
            reset_pid(get_error(s));
        }
        white_ticks = 0U;
        return 1U;
    }

    /* 2. Avansam scurt la SCAN_SPEED si verificam robust linia din fata (S12..S15) */
    uint8_t straight_hits = 0U;
    for (uint16_t i = 0U; i < FWD_CHECK_TICKS; i++)
    {
        delay_ms_blocking(LOOP_MS);
        s = read_sensors();
        if (i >= (FWD_CHECK_TICKS / 2U) && (s & 0b00111100U) != 0U)
        {
            straight_hits++;
        }
    }

    uint8_t has_straight = (straight_hits >= 2U) ? 1U : 0U;

    uint16_t align_ticks = had_momentum ? FWD_ALIGN_TICKS_FAST : FWD_ALIGN_TICKS;
    uint8_t did_turn = 0U;

    /* Intersectie reala = minim 2 ramuri (+, T, L+F, R+F).
     * Colt simplu (1 singura ramura) = viraj fortat, NU intra si NU consuma din buffer. */
    uint8_t branches = (uint8_t)(has_left + has_right + has_straight);
    uint8_t is_intersection = (branches >= 2U);

    /* 3. Decizia */
    if (!is_intersection)
    {
        if (has_right)
        {
            turn_right_90(align_ticks);
            did_turn = 1U;
        }
        else if (has_left)
        {
            turn_left_90(align_ticks);
            did_turn = 1U;
        }
    }
    else if (solve_mode && solve_idx < path_len)
    {
        /* MOD SOLVE: urmeaza direct buffer-ul minimizat */
        move_t next_move = path_buf[solve_idx++];
        switch (next_move)
        {
            case MOVE_R:
                turn_right_90(align_ticks);
                did_turn = 1U;
                break;

            case MOVE_L:
                turn_left_90(align_ticks);
                did_turn = 1U;
                break;

            case MOVE_U:
                turn_around_180();
                did_turn = 1U;
                break;

            case MOVE_F:
            default:
                turn_cooldown = STRAIGHT_COOLDOWN_TICKS;
                break;
        }
    }
    else
    {
        /* MOD EXPLORE (0b00) sau fallback: regula mainii drepte + memorare in buffer */
        if (has_right)
        {
            turn_right_90(align_ticks);
            if (!solve_mode) record_move(MOVE_R);
            did_turn = 1U;
        }
        else if (has_left && has_straight)
        {
            /* Stanga + fata -> continuam drept */
            if (!solve_mode) record_move(MOVE_F);
            turn_cooldown = STRAIGHT_COOLDOWN_TICKS;
        }
        else if (has_left)
        {
            turn_left_90(align_ticks);
            if (!solve_mode) record_move(MOVE_L);
            did_turn = 1U;
        }
    }

    if (did_turn)
    {
        turn_cooldown = TURN_COOLDOWN_TICKS;
        deadend_armed = 0U;
        line_seen_ticks = 0U;
        last_line_error = 0;
        reset_pid(0);
    }
    else if (s != 0U)
    {
        reset_pid(get_error(s));
    }

    white_ticks = 0U;
    return 1U;
}

/* Returneaza 1 daca a tratat/confirmat un deadend */
static uint8_t handle_dead_end(uint8_t s, uint8_t solve_mode)
{
    if (s != 0U)
    {
        white_ticks = 0U;
        last_line_error = get_error(s);

        if (turn_cooldown == 0U && !deadend_armed && ++line_seen_ticks >= DEADEND_REARM_TICKS)
        {
            deadend_armed = 1U;
        }
        return 0U;
    }

    reset_straight_boost();
    line_seen_ticks = 0U;

    if (!deadend_armed || turn_cooldown > 0U)
    {
        white_ticks = 0U;
        return 0U;
    }

    uint8_t exited_straight = (last_line_error >= -22 && last_line_error <= 22);
    uint16_t confirm_limit  = exited_straight ? DEADEND_CONFIRM_TICKS : DEADEND_LOST_TICKS;

    if (++white_ticks >= confirm_limit)
    {
        peak_speed = BASE_SPEED;
        fast_inertia_ticks = 0U;
        turn_around_180();
        if (!solve_mode)
        {
            record_move(MOVE_U);
        }
        white_ticks = 0U;
        line_seen_ticks = 0U;
        deadend_armed = 0U;
        last_line_error = 0;
        reset_pid(0);
        turn_cooldown = TURN_COOLDOWN_TICKS;
        return 1U;
    }

    if (last_line_error >= -10 && last_line_error <= 10)
    {
        HbridgeSpeed(&g_hbridge, BASE_SPEED, BASE_SPEED);
        return 1U;
    }

    return 0U;
}

static void run_maze_step(uint8_t solve_mode)
{
    uint8_t sensors = read_sensors();

    if (handle_intersection_or_end(sensors, solve_mode))
    {
        return;
    }

    if (handle_dead_end(sensors, solve_mode))
    {
        delay_ms_blocking(LOOP_MS);
        return;
    }

    /* La pornire, daca nu a vazut inca linia, merge drept incet in loc sa vireze brusc */
    if (sensors == 0U && !deadend_armed && last_error == 0)
    {
        HbridgeSpeed(&g_hbridge, BASE_SPEED, BASE_SPEED);
        delay_ms_blocking(LOOP_MS);
        return;
    }

    int16_t error = get_error(sensors);
    int32_t correction = calculate_correction(error);
    int16_t max_straight = solve_mode ? SOLVE_STRAIGHT_SPEED : STRAIGHT_SPEED;

    /* Pre-franare timpurie cu S10 (dreapta) / S17 (stanga) cand robotul e in boost */
    uint8_t outer_hit = ((sensors & 0b10000001U) != 0U) ? 1U : 0U;
    if (turn_cooldown == 0U && current_speed > BASE_SPEED && outer_hit)
    {
        if (current_speed > peak_speed)
        {
            peak_speed = current_speed;
        }
        fast_inertia_ticks = FAST_INERTIA_TICKS;
        straight_ticks = 0U;
        current_speed = SCAN_SPEED;
    }
    else
    {
        /* Viteza adaptata lin: accelereaza pe linie dreapta, incetineste progresiv in curbe */
        int16_t target_speed = BASE_SPEED;
        if (turn_cooldown == 0U && !outer_hit && sensors != 0U && error >= -10 && error <= 10)
        {
            if (straight_ticks < STRAIGHT_DELAY_TICKS)
            {
                straight_ticks++;
            }
            else
            {
                target_speed = max_straight;
            }
        }
        else
        {
            straight_ticks = 0U;
            int16_t curve_drop = (int16_t)(CURVE_SLOW_GAIN * abs_f(filtered_error));
            target_speed = clamp(BASE_SPEED - curve_drop, CURVE_MIN_SPEED, BASE_SPEED);
        }

        if (current_speed < target_speed)
        {
            current_speed += STRAIGHT_RAMP_UP_STEP;
            if (current_speed > target_speed) current_speed = target_speed;
        }
        else if (current_speed > target_speed)
        {
            current_speed -= SPEED_RAMP_DOWN_STEP;
            if (current_speed < target_speed) current_speed = target_speed;
        }
    }

    if (current_speed > BASE_SPEED)
    {
        if (current_speed > peak_speed)
        {
            peak_speed = current_speed;
        }
        fast_inertia_ticks = FAST_INERTIA_TICKS;
    }
    else if (fast_inertia_ticks > 0U)
    {
        fast_inertia_ticks--;
        if (fast_inertia_ticks == 0U)
        {
            peak_speed = BASE_SPEED;
        }
    }

    /* Eroarea e negativa spre S10 (dreapta) => speedR scade, speedL creste => vireaza dreapta.
     * Pe acest sasiu, argumentele HbridgeSpeed sunt (motor_dreapta, motor_stanga). */
    int16_t speedR = clamp(current_speed + correction, MIN_SPEED, MAX_SPEED);
    int16_t speedL = clamp(current_speed - correction, MIN_SPEED, MAX_SPEED);

    HbridgeSpeed(&g_hbridge, speedR, speedL);

    delay_ms_blocking(LOOP_MS);
}

int main(void)
{
    BOARD_InitHardware();
    BOARD_InitBootPins();
    BOARD_InitBootPeripherals();

    HbridgeInit(&g_hbridge,
                CTIMER0_PERIPHERAL,
                CTIMER0_PWM_PERIOD_CH,
                CTIMER0_PWM_1_CHANNEL,
                CTIMER0_PWM_2_CHANNEL,
                GPIO0, 24U,
                GPIO0, 27U);

    stable_state = read_states();
    candidate_state = stable_state;
    uint8_t prev_state = 0xFFU;

    while (1)
    {
        uint8_t state = read_states_debounced();

        if (state == STATE_EXPLORE) /* 0b00 */
        {
            if (prev_state != STATE_EXPLORE)
            {
                path_len = 0U;
                solve_idx = 0U;
                path_minimized = 0U;
                solve_running = 0U;
                reset_motion_state();
                prev_state = STATE_EXPLORE;
            }
            run_maze_step(0U);
        }
        else if (state == STATE_MINIMIZE || state == STATE_SOLVE) /* 0b01 sau 0b11 */
        {
            uint8_t was_in_post_mode = (prev_state == STATE_MINIMIZE || prev_state == STATE_SOLVE) ? 1U : 0U;
            uint8_t toggle_bit = (uint8_t)(state & STATE_SOLVE_TOGGLE_BIT);

            if (!was_in_post_mode)
            {
                /* Intrare din Explore / boot / pauza: opreste, minimizeaza si retine bitul 2 */
                HbridgeBrake(&g_hbridge);
                delay_ms_blocking(100U);
                HbridgeSpeed(&g_hbridge, 0, 0);

                if (!path_minimized)
                {
                    minimize_path();
                    path_minimized = 1U;
                }

                solve_running = 0U;
                solve_toggle_ref = toggle_bit;
                reset_motion_state();
            }
            else if (toggle_bit != solve_toggle_ref)
            {
                /* Bitul 2 (0b10) a fost comutat (0->1 sau 1->0) => toggle START/STOP solve */
                solve_toggle_ref = toggle_bit;

                if (!solve_running)
                {
                    if (!path_minimized)
                    {
                        minimize_path();
                        path_minimized = 1U;
                    }
                    solve_idx = 0U;
                    reset_motion_state();
                    solve_running = 1U;

                    if (SOLVE_START_DELAY_MS > 0U)
                    {
                        HbridgeBrake(&g_hbridge);
                        for (uint32_t waited = 0U; waited < SOLVE_START_DELAY_MS; waited += LOOP_MS)
                        {
                            delay_ms_blocking(LOOP_MS);
                            uint8_t cur = read_states_debounced();
                            if (cur != state)
                            {
                                /* Anulat din switch inainte sa plece */
                                HbridgeSpeed(&g_hbridge, 0, 0);
                                solve_running = 0U;
                                if (cur == STATE_MINIMIZE || cur == STATE_SOLVE)
                                {
                                    solve_toggle_ref = (uint8_t)(cur & STATE_SOLVE_TOGGLE_BIT);
                                    state = cur;
                                }
                                break;
                            }
                        }
                    }
                }
                else
                {
                    /* Oprire manuala daca dai toggle in timpul rezolvarii */
                    HbridgeBrake(&g_hbridge);
                    delay_ms_blocking(100U);
                    HbridgeSpeed(&g_hbridge, 0, 0);
                    solve_running = 0U;
                    reset_motion_state();
                }
            }

            prev_state = state;

            if (solve_running)
            {
                run_maze_step(1U);
            }
            else
            {
                delay_ms_blocking(LOOP_MS);
            }
        }
        else
        {
            /* Orice alt state (ex: 0b10) = pauza fara sa piarda buffer-ul */
            if (prev_state != state)
            {
                HbridgeBrake(&g_hbridge);
                delay_ms_blocking(100U);
                HbridgeSpeed(&g_hbridge, 0, 0);
                solve_running = 0U;
                prev_state = state;
            }
            delay_ms_blocking(LOOP_MS);
        }
    }
}
