/******************************************************************************
 * Cpu0_Main.c - Commande BLDC 6 pas par capteurs Hall (fichier unique)
 * Portage du code CCS PIC18F25K40 vers AURIX TC375 Lite Kit V2 (iLLD)
 *
 * Principe identique au PIC :
 *   - PIC : CCP1 (PWM) est routé par PPS vers AH, BH ou CH.
 *   - AURIX : 3 canaux GTM/TOM tournent en permanence avec le même duty ;
 *     l'"aiguillage" se fait en commutant le multiplexeur de sortie de la
 *     broche (IOCR) entre la fonction alternative TOM (= PWM) et le GPIO
 *     forcé à 0. La commutation est immédiate, comme le PPS du PIC.
 *   - Low-side : GPIO push-pull.
 *   - Hall + Frein : GPIO en entrée avec pull-up.
 *   - Potentiomètre : EVADC 12 bits en conversion continue (queue + refill).
 *
 * !!! Toutes les broches sont regroupées dans la section CONFIGURATION.
 * !!! Vérifiez-les avec le schéma du kit et IfxGtm_PinMap.h / IfxPort_PinMap.h
 ******************************************************************************/
#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "IfxScuWdt.h"
#include "IfxPort.h"
#include "IfxStm.h"
#include "IfxGtm.h"
#include "IfxGtm_Cmu.h"
#include "IfxGtm_Tom_Pwm.h"
#include "IfxGtm_PinMap.h"
#include "IfxEvadc_Adc.h"

/* ========================================================================== */
/*                               CONFIGURATION                                */
/* ========================================================================== */

/* ---------- Entrées Hall (PIC : A0, A1, A2) ---------- */
#define HALL_A_PORT     (&MODULE_P00)
#define HALL_A_PIN      1
#define HALL_B_PORT     (&MODULE_P00)
#define HALL_B_PIN      2
#define HALL_C_PORT     (&MODULE_P00)
#define HALL_C_PIN      3

/* ---------- Entrée frein (PIC : C6, pull-up, 1 = marche, 0 = frein) ---------- */
#define FREIN_PORT      (&MODULE_P00)
#define FREIN_PIN       4

/* ---------- High-side : sorties PWM GTM/TOM (PIC : C0, C2, C4) ----------
 * Les 3 canaux doivent être sur le même TOM. Noms à vérifier dans
 * IfxGtm_PinMap.h de votre version d'iLLD.                                   */
#define PWM_AH_MAP      IfxGtm_TOM0_8_TOUT0_P02_0_OUT    /* AH = P02.0 */
#define PWM_BH_MAP      IfxGtm_TOM0_9_TOUT1_P02_1_OUT    /* BH = P02.1 */
#define PWM_CH_MAP      IfxGtm_TOM0_11_TOUT3_P02_3_OUT   /* CH = P02.3 */

/* ---------- Low-side : GPIO (PIC : C1, C3, C5) ---------- */
/* Simples GPIO : n'importe quelle broche libre du kit convient */
#define AL_PORT         (&MODULE_P02)
#define AL_PIN          4     /* AL = P02.4 */
#define BL_PORT         (&MODULE_P02)
#define BL_PIN          5     /* BL = P02.5 */
#define CL_PORT         (&MODULE_P02)
#define CL_PIN          6     /* CL = P02.6 */

/* ---------- Potentiomètre : EVADC 12 bits (0..4095), broche AN36 ----------
 * (sur le PIC d'origine : canal AN3 en 10 bits)
 * Groupe et canal de AN36 : chercher "AN36" dans IfxEvadc_PinMap.h
 * ex. IfxEvadc_GxCHy_AN36_IN -> GroupId_x et ChannelId_y                   */
#define POT_ADC_GROUP   IfxEvadc_GroupId_0        /* à remplacer par x */
#define POT_ADC_CHANNEL IfxEvadc_ChannelId_0      /* à remplacer par y */

/* ---------- PWM ---------- */
#define PWM_FREQ_HZ         20000u   /* PIC : 64MHz/4/4/200 = 20 kHz          */
#define DUTY_MAX_PERMIL     1000u    /* PIC : DUTY_MAX 800 = 100 % du cycle   */
                                     /* Conseil : 950 pour laisser recharger  */
                                     /* les condensateurs bootstrap.          */

/* ---------- Seuils potentiomètre (ADC 12 bits = PIC 10 bits x 4) ---------- */
#define POT_ZERO        412u    /* PIC 103 : en dessous -> duty 0             */
#define POT_FULL        3684u   /* PIC 921 : au-dessus  -> duty max           */

/* ---------- Temps mort à la commutation (PIC : delay_us(2)) ---------- */
#define DEADTIME_US     2u

/* ---------- Mode de freinage ----------
 * 0 = roue libre   : tous les transistors OFF
 * 1 = frein dynamique : high-side OFF, 3 low-side ON (phases court-circuitées) */
#define BRAKE_MODE      1

/* ---------- Mode diagnostic ----------
 * 1 = PWM permanente sur AH (P02.0), sans capteurs Hall ni frein.
 *     Low-side toujours OFF (aucun courant dans le pont).
 *     Rapport cyclique = g_potDiag (modifiable dans le code ou en direct
 *     dans la vue Expressions du débogueur).
 * 0 = fonctionnement normal (Hall + potentiomètre + frein)               */
#define DIAG_MODE       1

/* Source du rapport cyclique en mode diagnostic :
 * 1 = potentiomètre (ADC -> g_pot)
 * 0 = valeur fixe g_potDiag                                              */
#define DIAG_USE_POT    1

/* ========================================================================== */
/*                              VARIABLES                                     */
/* ========================================================================== */
#define HALL_NONE   0xFFu
#define PHASE_A     0u
#define PHASE_B     1u
#define PHASE_C     2u

typedef struct
{
    IfxGtm_Tom_ToutMap   *map;     /* broche + canal TOM                     */
    IfxGtm_Tom_Pwm_Driver drv;     /* driver iLLD du canal                    */
} HighSide;

static HighSide g_hs[3] = {
    { &PWM_AH_MAP },
    { &PWM_BH_MAP },
    { &PWM_CH_MAP },
};

static IfxEvadc_Adc         g_evadc;
static IfxEvadc_Adc_Group   g_evadcGroup;
static IfxEvadc_Adc_Channel g_evadcPot;

static uint32  g_periodTicks;           /* période PWM en ticks GTM          */
static uint8   g_lastHall    = HALL_NONE;
static uint16  g_pot         = 0;
static uint32  g_dutyPermil  = 0;
static boolean g_brakeActive = FALSE;

/* Valeur "potentiomètre" utilisée en mode diagnostic (0..4095)
 * 412 -> 0 %   2048 -> 50 %   3684 -> 100 %                               */
volatile uint16 g_potDiag    = 2048;

/* ========================================================================== */
/*                              OUTILS                                        */
/* ========================================================================== */
static void wait_us(uint32 us)
{
    IfxStm_waitTicks(&MODULE_STM0, IfxStm_getTicksFromMicroseconds(&MODULE_STM0, us));
}

static void wait_ms(uint32 ms)
{
    IfxStm_waitTicks(&MODULE_STM0, IfxStm_getTicksFromMilliseconds(&MODULE_STM0, ms));
}

/* Broche high-side "parquée" : GPIO forcé à 0 (équivalent PWM3 duty 0 du PIC) */
static void hs_park(uint8 phase)
{
    Ifx_P *port = g_hs[phase].map->pin.port;
    uint8  pin  = g_hs[phase].map->pin.pinIndex;
    IfxPort_setPinLow(port, pin);
    IfxPort_setPinModeOutput(port, pin, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
}

/* Broche high-side reliée au TOM (équivalent pin_select("CCP1OUT", ...)) */
static void hs_route(uint8 phase)
{
    IfxPort_setPinModeOutput(g_hs[phase].map->pin.port,
                             g_hs[phase].map->pin.pinIndex,
                             IfxPort_OutputMode_pushPull,
                             g_hs[phase].map->select);
}

static void low_sides_off(void)
{
    IfxPort_setPinLow(AL_PORT, AL_PIN);
    IfxPort_setPinLow(BL_PORT, BL_PIN);
    IfxPort_setPinLow(CL_PORT, CL_PIN);
}

static void low_sides_on(void)
{
    IfxPort_setPinHigh(AL_PORT, AL_PIN);
    IfxPort_setPinHigh(BL_PORT, BL_PIN);
    IfxPort_setPinHigh(CL_PORT, CL_PIN);
}

/* Tout OFF : high-side parqués à 0 + low-side à 0 */
static void all_off(void)
{
    hs_park(PHASE_A);
    hs_park(PHASE_B);
    hs_park(PHASE_C);
    low_sides_off();
}

/* Équivalent route_pwm_to() : une seule high-side reçoit la PWM */
static void route_pwm_to(uint8 phase)
{
    hs_park(PHASE_A);
    hs_park(PHASE_B);
    hs_park(PHASE_C);
    hs_route(phase);
}

/* Équivalent set_pwm1_duty() : même duty sur les 3 canaux,
 * pris en compte à la fin de la période en cours (registres shadow) */
static void set_duty(uint32 permil)
{
    uint32 ticks = (g_periodTicks * permil) / 1000u;
    uint8  i;
    for (i = 0; i < 3; i++)
    {
        IfxGtm_Tom_Ch_setCompareOneShadow(g_hs[i].drv.tom, g_hs[i].drv.tomChannel, (uint16)ticks);
    }
}

static uint8 read_hall(void)
{
    uint8 h = 0;
    if (IfxPort_getPinState(HALL_A_PORT, HALL_A_PIN)) h |= 0x01;
    if (IfxPort_getPinState(HALL_B_PORT, HALL_B_PIN)) h |= 0x02;
    if (IfxPort_getPinState(HALL_C_PORT, HALL_C_PIN)) h |= 0x04;
    return h;
}

/* Lecture non bloquante : garde l'ancienne valeur si pas de nouveau résultat */
static uint16 read_pot(void)
{
    Ifx_EVADC_G_RES res = IfxEvadc_Adc_getResult(&g_evadcPot);
    if (res.B.VF)
    {
        g_pot = (uint16)res.B.RESULT;
    }
    return g_pot;
}

/* Potentiomètre -> duty (en pour mille) */
static uint32 pot_to_duty(uint16 pot)
{
    if (pot < POT_ZERO)  return 0u;
    if (pot >= POT_FULL) return DUTY_MAX_PERMIL;
    return ((uint32)(pot - POT_ZERO) * DUTY_MAX_PERMIL) / (POT_FULL - POT_ZERO);
}

/* Table de commutation (identique au PIC) */
static void commutate(uint8 hall)
{
    switch (hall)
    {
        case 0x1: route_pwm_to(PHASE_A); IfxPort_setPinHigh(BL_PORT, BL_PIN); break;
        case 0x3: route_pwm_to(PHASE_A); IfxPort_setPinHigh(CL_PORT, CL_PIN); break;
        case 0x2: route_pwm_to(PHASE_B); IfxPort_setPinHigh(CL_PORT, CL_PIN); break;
        case 0x6: route_pwm_to(PHASE_B); IfxPort_setPinHigh(AL_PORT, AL_PIN); break;
        case 0x4: route_pwm_to(PHASE_C); IfxPort_setPinHigh(AL_PORT, AL_PIN); break;
        case 0x5: route_pwm_to(PHASE_C); IfxPort_setPinHigh(BL_PORT, BL_PIN); break;
        default:  all_off(); break;      /* 000 ou 111 : capteur en défaut */
    }
}

/* ========================================================================== */
/*                              INITIALISATION                                */
/* ========================================================================== */
static void init_gpio(void)
{
    /* Entrées Hall + frein avec pull-up (PIC : port_a_pullups / port_c_pullups) */
    IfxPort_setPinModeInput(HALL_A_PORT, HALL_A_PIN, IfxPort_InputMode_pullUp);
    IfxPort_setPinModeInput(HALL_B_PORT, HALL_B_PIN, IfxPort_InputMode_pullUp);
    IfxPort_setPinModeInput(HALL_C_PORT, HALL_C_PIN, IfxPort_InputMode_pullUp);
    IfxPort_setPinModeInput(FREIN_PORT,  FREIN_PIN,  IfxPort_InputMode_pullUp);

    /* Low-side : sortie à 0 avant de passer en mode sortie */
    low_sides_off();
    IfxPort_setPinModeOutput(AL_PORT, AL_PIN, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
    IfxPort_setPinModeOutput(BL_PORT, BL_PIN, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
    IfxPort_setPinModeOutput(CL_PORT, CL_PIN, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);

    /* High-side parquées à 0 dès le départ */
    hs_park(PHASE_A);
    hs_park(PHASE_B);
    hs_park(PHASE_C);
}

static void init_pwm(void)
{
    IfxGtm_Tom_Pwm_Config cfg;
    float32 fxclk;
    uint8   i;

    IfxGtm_enable(&MODULE_GTM);
    IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_FXCLK);

    /* Période calculée à partir de l'horloge réelle du GTM */
    fxclk         = IfxGtm_Cmu_getFxClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Fxclk_0, TRUE);
    g_periodTicks = (uint32)(fxclk / (float32)PWM_FREQ_HZ);

    for (i = 0; i < 3; i++)
    {
        IfxGtm_Tom_Pwm_initConfig(&cfg, &MODULE_GTM);
        cfg.tom                      = g_hs[i].map->tom;
        cfg.tomChannel               = g_hs[i].map->channel;
        cfg.clock                    = IfxGtm_Tom_Ch_ClkSrc_cmuFxclk0;
        cfg.period                   = (uint16)g_periodTicks;   /* TOM = compteur 16 bits */
        cfg.dutyCycle                = 0;
        cfg.signalLevel              = Ifx_ActiveState_high;
        cfg.synchronousUpdateEnabled = TRUE;   /* mise à jour en fin de période */
        cfg.pin.outputPin            = g_hs[i].map;
        cfg.pin.outputMode           = IfxPort_OutputMode_pushPull;
        cfg.pin.padDriver            = IfxPort_PadDriver_cmosAutomotiveSpeed1;

        IfxGtm_Tom_Pwm_init(&g_hs[i].drv, &cfg);
        IfxGtm_Tom_Pwm_start(&g_hs[i].drv, TRUE);

        /* init() a mis la broche en fonction TOM : on la re-parque à 0 */
        hs_park(i);
    }
}

static void init_adc(void)
{
    IfxEvadc_Adc_Config        modCfg;
    IfxEvadc_Adc_GroupConfig   grpCfg;
    IfxEvadc_Adc_ChannelConfig chCfg;

    IfxEvadc_Adc_initModuleConfig(&modCfg, &MODULE_EVADC);
    IfxEvadc_Adc_initModule(&g_evadc, &modCfg);

    IfxEvadc_Adc_initGroupConfig(&grpCfg, &g_evadc);
    grpCfg.groupId                                  = POT_ADC_GROUP;
    grpCfg.master                                   = POT_ADC_GROUP;
    grpCfg.arbiter.requestSlotQueue0Enabled         = TRUE;
    grpCfg.queueRequest[0].triggerConfig.gatingMode = IfxEvadc_GatingMode_always;
    IfxEvadc_Adc_initGroup(&g_evadcGroup, &grpCfg);

    IfxEvadc_Adc_initChannelConfig(&chCfg, &g_evadcGroup);
    chCfg.channelId      = POT_ADC_CHANNEL;
    chCfg.resultRegister = (IfxEvadc_ChannelResult)POT_ADC_CHANNEL;
    IfxEvadc_Adc_initChannel(&g_evadcPot, &chCfg);

    /* Conversion continue : le canal se remet dans la queue après chaque conversion */
    IfxEvadc_Adc_addToQueue(&g_evadcPot, IfxEvadc_RequestSource_queue0, IFXEVADC_QUEUE_REFILL);
    IfxEvadc_Adc_startQueue(&g_evadcGroup, IfxEvadc_RequestSource_queue0);
}

static void Bldc_init(void)
{
    init_gpio();
    init_pwm();
    init_adc();

    /* Précharge bootstrap : high-side à 0, AL/BL/CL à 1 pendant 20 ms */
    low_sides_on();
    wait_ms(20);
    all_off();

    g_lastHall    = HALL_NONE;
    g_brakeActive = FALSE;

#if DIAG_MODE == 1
    /* Diagnostic : low-side OFF, seule AH (P02.0) reçoit la PWM */
    all_off();
    route_pwm_to(PHASE_A);
#endif
}

/* ========================================================================== */
/*                              BOUCLE PRINCIPALE                             */
/* ========================================================================== */
static void Bldc_step(void)
{
#if DIAG_MODE == 1
    /* Diagnostic : PWM sur P02.0 uniquement, Hall et frein ignorés */
#if DIAG_USE_POT == 1
    g_dutyPermil = pot_to_duty(read_pot());   /* rapport cyclique = potentiomètre */
#else
    (void)read_pot();                         /* g_pot reste visible au débogueur */
    g_dutyPermil = pot_to_duty(g_potDiag);    /* rapport cyclique = valeur fixe   */
#endif
    set_duty(g_dutyPermil);
#else

    if (IfxPort_getPinState(FREIN_PORT, FREIN_PIN))    /* 1 = pas de frein */
    {
        if (g_brakeActive)
        {
            /* Sortie du freinage : tout couper puis forcer une commutation */
            g_brakeActive = FALSE;
            all_off();
            wait_us(DEADTIME_US);
            g_lastHall = HALL_NONE;
        }

        g_dutyPermil = pot_to_duty(read_pot());

        {
            uint8 hall = read_hall();
            if (hall != g_lastHall)
            {
                g_lastHall = hall;
                all_off();
                wait_us(DEADTIME_US);
                commutate(hall);
            }
        }

        set_duty(g_dutyPermil);
    }
    else                                               /* 0 = frein */
    {
        if (!g_brakeActive)
        {
            g_brakeActive = TRUE;
            all_off();                  /* high-side et low-side OFF d'abord */
            wait_us(DEADTIME_US);
            set_duty(0);
#if BRAKE_MODE == 1
            low_sides_on();             /* frein dynamique */
#endif
            g_lastHall = HALL_NONE;
        }
    }
#endif
}

/* ========================================================================== */
/*                              MAIN (CPU0)                                   */
/* ========================================================================== */
/* Nom imposé par Cpu1_Main.c / Cpu2_Main.c (extern cpuSyncEvent) */
IFX_ALIGN(4) IfxCpu_syncEvent cpuSyncEvent = 0;

void core0_main(void)
{
    IfxCpu_enableInterrupts();

    /* Watchdogs désactivés (équivalent NOWDT du PIC) */
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
    IfxScuWdt_disableSafetyWatchdog(IfxScuWdt_getSafetyWatchdogPassword());

    /* Synchronisation des cœurs (template ADS) */
    IfxCpu_emitEvent(&cpuSyncEvent);
    IfxCpu_waitEvent(&cpuSyncEvent, 1);

    Bldc_init();

    while (1)
    {
        Bldc_step();
    }
}

