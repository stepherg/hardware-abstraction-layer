/*
 * If not stated otherwise in this file or this component's Licenses.txt file the
 * following copyright and licenses apply:
 *
 * Copyright 2015 RDK Management
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
*/

/**********************************************************************
    module: wifi_hal. Docker / simulation stub implementationc  
    All getters return sensible defaults; all setters store into per-radio /
    per-AP in-memory state so that a subsequent get reflects the set value.
**********************************************************************/

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "wifi_hal.h"

/* ------------------------------------------------------------------ */
/*  Build-time guards                                                  */
/* ------------------------------------------------------------------ */
#ifndef WIFI_HAL_MAJOR_VERSION
#define WIFI_HAL_MAJOR_VERSION   2
#endif
#ifndef WIFI_HAL_MINOR_VERSION
#define WIFI_HAL_MINOR_VERSION   2
#endif
#ifndef WIFI_HAL_MAINTENANCE_VERSION
#define WIFI_HAL_MAINTENANCE_VERSION 1
#endif

#ifndef RETURN_OK
#define RETURN_OK  0
#endif
#ifndef RETURN_ERR
#define RETURN_ERR -1
#endif

/* ------------------------------------------------------------------ */
/*  Simulation limits                                                  */
/* ------------------------------------------------------------------ */
#define SIM_MAX_RADIOS  3
#define SIM_MAX_APS     24

/* ------------------------------------------------------------------ */
/*  Per-radio state                                                    */
/* ------------------------------------------------------------------ */
typedef struct {
    BOOL    enabled;
    BOOL    status;         /* operational up/down */
    ULONG   channel;
    CHAR    countryCode[8];
    CHAR    channelBandwidth[16];
    CHAR    guardInterval[16];
    CHAR    extChannel[8];
    ULONG   transmitPower;
    INT     mcs;
    UINT    beaconPeriod;
    INT     carrierSenseThreshold;
    BOOL    dfsEnable;
    BOOL    dcsEnable;
    CHAR    dcsChannelPool[256];
    INT     dcsScanInterval;
    INT     dcsScanDwell;
    BOOL    autoChannel;
    BOOL    ieee80211hEnabled;
    BOOL    amsdueEnable;
    BOOL    rdgEnable;            /* Reverse Direction Grant */
    BOOL    declineBARequest;
    BOOL    autoBlockAck;
    BOOL    greenfieldEnable;
    BOOL    igmpSnooping;
    BOOL    statsEnable;
    BOOL    stbcEnable;
    BOOL    excludeDfs;
    INT     txChainMask;
    INT     rxChainMask;
    ULONG   uplTime;              /* seconds since "start" */
    ULONG   resetCount;
    ULONG   dfsPeriod;
    ULONG   autoChRefreshPeriod;
    CHAR    standard[32];         /* "n" or "ac" or "ax" */
    CHAR    operDataRates[128];
    CHAR    basicDataRates[128];
    INT     bandUtilization;      /* % */
    BOOL    statsRadioEnable;
    INT     buThreshold;          /* band steering */
    INT     rssiThreshold;        /* band steering */
    INT     phyRateThreshold;     /* band steering */
    INT     overloadInactiveTime;
    INT     idleInactiveTime;
    ULONG   channelWeights;
    wifi_radioTrafficStatsMeasure_t trafficMeasure;
    BOOL    radiusAcctEnable;
    CHAR    atmMwwWeight[32];
} sim_radio_t;

/* ------------------------------------------------------------------ */
/*  Per-AP state                                                       */
/* ------------------------------------------------------------------ */
typedef struct {
    BOOL    enabled;
    BOOL    ssidEnabled;
    CHAR    ssid[64];
    CHAR    beaconType[32];
    CHAR    beaconRate[32];
    CHAR    wpaEncMode[32];
    CHAR    secModeEnabled[32];
    CHAR    preSharedKey[128];
    CHAR    keyPassphrase[128];
    CHAR    mfpConfig[32];
    BOOL    ssidAdvertise;
    BOOL    wmmEnable;
    BOOL    wmmUapsd;
    BOOL    isolation;
    UINT    retryLimit;
    UINT    maxAssocDevices;
    UINT    hwmThreshold;
    UINT    hwmReached;
    UINT    hwm;
    INT     radioIndex;
    INT     vlanId;
    CHAR    bridgeName[32];
    CHAR    bridgeIP[32];
    CHAR    bridgeSubnet[32];
    BOOL    wpsEnable;
    CHAR    wpsConfigMethods[64];
    ULONG   wpsPin;
    INT     aclFilterMode;        /* 0=off 1=whitelist 2=blacklist */
    CHAR    aclDevices[4096];     /* newline-separated MACs */
    UINT    aclDeviceNum;
    CHAR    radiusIP[64];
    UINT    radiusPort;
    CHAR    radiusSecret[64];
    CHAR    radiusIP2[64];
    UINT    radiusPort2;
    CHAR    radiusSecret2[64];
    wifi_radius_setting_t radiusSettings;
    CHAR    acctIP[64];
    UINT    acctPort;
    CHAR    acctSecret[64];
    CHAR    acctIP2[64];
    UINT    acctPort2;
    CHAR    acctSecret2[64];
    INT     mgmtPowerControl;     /* dBm */
    INT     dtimInterval;
    INT     beaconInterval;
    BOOL    bssTransitionActivate;
    BOOL    neighborReportActivate;
    INT     csaDeauth;
    INT     wpaRekeyInterval;
    ULONG   highWatermarkDate;
} sim_ap_t;

/* ------------------------------------------------------------------ */
/*  Band steering global state                                         */
/* ------------------------------------------------------------------ */
static BOOL  g_bsEnable = FALSE;
static CHAR  g_bsApGroup[256] = "0,1";

/* ------------------------------------------------------------------ */
/*  Callback registrations (fire-and-forget stubs)                    */
/* ------------------------------------------------------------------ */
static wifi_newApAssociatedDevice_callback  g_newAssoc_cb  = NULL;
static wifi_apDeAuthEvent_callback          g_deAuth_cb    = NULL;
static wifi_apDisassociatedDevice_callback  g_disassoc_cb  = NULL;
static wifi_chan_eventCB_t                  g_chanEvent_cb = NULL;

/* ------------------------------------------------------------------ */
/*  Global state tables                                                */
/* ------------------------------------------------------------------ */
static sim_radio_t g_radio[SIM_MAX_RADIOS];
static sim_ap_t    g_ap[SIM_MAX_APS];
static int         g_initialized = 0;

/* ------------------------------------------------------------------ */
/*  Defaults helpers                                                   */
/* ------------------------------------------------------------------ */
static const ULONG  default_channel[SIM_MAX_RADIOS] = {6, 36, 1};
static const char  *default_standard[SIM_MAX_RADIOS] = {"n", "ac", "ax"};
static const ULONG  default_txpower[SIM_MAX_RADIOS]  = {100, 100, 100};

static void sim_init_defaults(void)
{
    int i;
    for (i = 0; i < SIM_MAX_RADIOS; i++) {
        sim_radio_t *r = &g_radio[i];
        r->enabled          = FALSE;
        r->status           = FALSE;
        r->channel          = default_channel[i];
        snprintf(r->countryCode, sizeof(r->countryCode), "US");
        snprintf(r->channelBandwidth, sizeof(r->channelBandwidth), "20MHz");
        snprintf(r->guardInterval, sizeof(r->guardInterval), "Auto");
        snprintf(r->extChannel, sizeof(r->extChannel), "Auto");
        r->transmitPower    = default_txpower[i];
        r->mcs              = -1; /* auto */
        r->beaconPeriod     = 100;
        r->carrierSenseThreshold = -95;
        r->dfsEnable        = FALSE;
        r->dcsEnable        = FALSE;
        snprintf(r->dcsChannelPool, sizeof(r->dcsChannelPool), "");
        r->dcsScanInterval  = 1800;
        r->dcsScanDwell     = 100;
        r->autoChannel      = TRUE;
        r->ieee80211hEnabled = FALSE;
        r->amsdueEnable     = TRUE;
        r->rdgEnable        = TRUE;
        r->declineBARequest = FALSE;
        r->autoBlockAck     = TRUE;
        r->greenfieldEnable = FALSE;
        r->igmpSnooping     = FALSE;
        r->statsEnable      = FALSE;
        r->stbcEnable       = FALSE;
        r->excludeDfs       = FALSE;
        r->txChainMask      = 3;
        r->rxChainMask      = 3;
        r->uplTime          = 0;
        r->resetCount       = 0;
        r->dfsPeriod        = 1800;
        r->autoChRefreshPeriod = 300;
        snprintf(r->standard, sizeof(r->standard), "%s", default_standard[i]);
        snprintf(r->operDataRates,  sizeof(r->operDataRates),  "6,9,12,18,24,36,48,54");
        snprintf(r->basicDataRates, sizeof(r->basicDataRates), "1,2,5.5,11");
        r->bandUtilization  = 0;
        r->statsRadioEnable = FALSE;
        r->buThreshold      = 75;
        r->rssiThreshold    = -75;
        r->phyRateThreshold = 6000;
        r->overloadInactiveTime = 10;
        r->idleInactiveTime     = 10;
        r->channelWeights   = 0;
        r->radiusAcctEnable = FALSE;
        snprintf(r->atmMwwWeight, sizeof(r->atmMwwWeight), "0");
    }

    for (i = 0; i < SIM_MAX_APS; i++) {
        sim_ap_t *a = &g_ap[i];
        a->enabled          = FALSE;
        a->ssidEnabled      = FALSE;
        snprintf(a->ssid, sizeof(a->ssid), "SimSSID_%d", i);
        snprintf(a->beaconType, sizeof(a->beaconType), "WPAand11i");
        snprintf(a->beaconRate, sizeof(a->beaconRate), "6Mbps");
        snprintf(a->wpaEncMode, sizeof(a->wpaEncMode), "AESEncryption");
        snprintf(a->secModeEnabled, sizeof(a->secModeEnabled), "None");
        snprintf(a->preSharedKey, sizeof(a->preSharedKey), "");
        snprintf(a->keyPassphrase, sizeof(a->keyPassphrase), "");
        snprintf(a->mfpConfig, sizeof(a->mfpConfig), "Disabled");
        a->ssidAdvertise    = TRUE;
        a->wmmEnable        = TRUE;
        a->wmmUapsd         = TRUE;
        a->isolation        = FALSE;
        a->retryLimit       = 8;
        a->maxAssocDevices  = 50;
        a->hwmThreshold     = 50;
        a->hwmReached       = 0;
        a->hwm              = 0;
        a->radioIndex       = (i < 8) ? 0 : (i < 16) ? 1 : 2;
        a->vlanId           = 100;
        snprintf(a->bridgeName, sizeof(a->bridgeName), "brlan0");
        snprintf(a->bridgeIP, sizeof(a->bridgeIP), "10.0.0.1");
        snprintf(a->bridgeSubnet, sizeof(a->bridgeSubnet), "255.255.255.0");
        a->wpsEnable        = FALSE;
        snprintf(a->wpsConfigMethods, sizeof(a->wpsConfigMethods), "PushButton,PIN");
        a->wpsPin           = 12345670;
        a->aclFilterMode    = 0;
        snprintf(a->aclDevices, sizeof(a->aclDevices), "");
        a->aclDeviceNum     = 0;
        snprintf(a->radiusIP, sizeof(a->radiusIP), "0.0.0.0");
        a->radiusPort       = 1812;
        snprintf(a->radiusSecret, sizeof(a->radiusSecret), "");
        snprintf(a->radiusIP2, sizeof(a->radiusIP2), "0.0.0.0");
        a->radiusPort2      = 1812;
        snprintf(a->radiusSecret2, sizeof(a->radiusSecret2), "");
        memset(&a->radiusSettings, 0, sizeof(a->radiusSettings));
        snprintf(a->acctIP, sizeof(a->acctIP), "0.0.0.0");
        a->acctPort         = 1813;
        snprintf(a->acctSecret, sizeof(a->acctSecret), "");
        snprintf(a->acctIP2, sizeof(a->acctIP2), "0.0.0.0");
        a->acctPort2        = 1813;
        snprintf(a->acctSecret2, sizeof(a->acctSecret2), "");
        a->mgmtPowerControl = 0;
        a->dtimInterval     = 1;
        a->beaconInterval   = 100;
        a->bssTransitionActivate   = FALSE;
        a->neighborReportActivate  = FALSE;
        a->csaDeauth               = 0;
        a->wpaRekeyInterval        = 86400;
        a->highWatermarkDate       = 0;
    }
}

/* ------------------------------------------------------------------ */
/*  Validation helpers                                                 */
/* ------------------------------------------------------------------ */
static inline int valid_radio(INT i) { return (i >= 0 && i < SIM_MAX_RADIOS); }
static inline int valid_ap(INT i)    { return (i >= 0 && i < SIM_MAX_APS); }

/* ------------------------------------------------------------------ */
/*  HAL lifecycle                                                      */
/* ------------------------------------------------------------------ */
INT wifi_getHalVersion(CHAR *output_string)
{
    if (!output_string) return RETURN_ERR;
    snprintf(output_string, 64, "%d.%d.%d",
             WIFI_HAL_MAJOR_VERSION, WIFI_HAL_MINOR_VERSION,
             WIFI_HAL_MAINTENANCE_VERSION);
    return RETURN_OK;
}

INT wifi_factoryReset(void)
{
    sim_init_defaults();
    return RETURN_OK;
}

INT wifi_factoryResetRadios(void)
{
    int i;
    for (i = 0; i < SIM_MAX_RADIOS; i++) {
        sim_radio_t *r = &g_radio[i];
        r->enabled = FALSE; r->channel = default_channel[i];
        r->transmitPower = default_txpower[i];
    }
    return RETURN_OK;
}

INT wifi_factoryResetRadio(int radioIndex)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].enabled = FALSE;
    g_radio[radioIndex].channel = default_channel[radioIndex];
    return RETURN_OK;
}

INT wifi_factoryResetAP(int apIndex)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    sim_ap_t *a = &g_ap[apIndex];
    a->enabled = FALSE;
    snprintf(a->ssid, sizeof(a->ssid), "SimSSID_%d", apIndex);
    snprintf(a->secModeEnabled, sizeof(a->secModeEnabled), "None");
    return RETURN_OK;
}

INT wifi_initRadio(INT radioIndex)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].enabled = TRUE;
    g_radio[radioIndex].status  = TRUE;
    return RETURN_OK;
}

INT wifi_init(void)
{
    if (!g_initialized) {
        sim_init_defaults();
        g_initialized = 1;
    }
    return RETURN_OK;
}

INT wifi_reset(void)
{
    sim_init_defaults();
    g_initialized = 1;
    return RETURN_OK;
}

INT wifi_down(void)
{
    int i;
    for (i = 0; i < SIM_MAX_RADIOS; i++) g_radio[i].status = FALSE;
    return RETURN_OK;
}

INT wifi_createInitialConfigFiles(void)                   { return RETURN_OK; }
INT wifi_restartHostApd(void)                             { return RETURN_OK; }
INT wifi_startHostApd(void)                               { return RETURN_OK; }
INT wifi_stopHostApd(void)                                { return RETURN_OK; }
INT wifi_createHostApdConfig(INT apIndex, BOOL createWpsCfg) { return RETURN_OK; }
INT wifi_applyRadioSettings(INT radioIndex)               { return RETURN_OK; }
INT wifi_applySSIDSettings(INT ssidIndex)                 { return RETURN_OK; }
INT wifi_createAp(INT apIndex, INT radioIndex, CHAR *essid, BOOL hideSsid) { return RETURN_OK; }
INT wifi_deleteAp(INT apIndex)                            { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Radio count / number                                               */
/* ------------------------------------------------------------------ */
INT wifi_getRadioNumberOfEntries(ULONG *output)
{
    if (!output) return RETURN_ERR;
    *output = SIM_MAX_RADIOS;
    return RETURN_OK;
}

INT wifi_getSSIDNumberOfEntries(ULONG *output)
{
    if (!output) return RETURN_ERR;
    *output = SIM_MAX_APS;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Radio enable / status / name                                       */
/* ------------------------------------------------------------------ */
INT wifi_getRadioEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].enabled;
    return RETURN_OK;
}

INT wifi_setRadioEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].enabled = enable;
    g_radio[radioIndex].status  = enable;
    return RETURN_OK;
}

INT wifi_getRadioStatus(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].status;
    return RETURN_OK;
}

INT wifi_getRadioIfName(INT radioIndex, CHAR *output_string)
{
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "wlan%d", radioIndex);
    return RETURN_OK;
}

INT wifi_getRadioMaxBitRate(INT radioIndex, CHAR *output_string)
{
    static const char *rates[] = {"300 Mb/s", "1.3 Gb/s", "2.4 Gb/s"};
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", rates[radioIndex]);
    return RETURN_OK;
}

INT wifi_getRadioSupportedFrequencyBands(INT radioIndex, CHAR *output_string)
{
    static const char *bands[] = {"2.4GHz", "5GHz", "6GHz"};
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", bands[radioIndex]);
    return RETURN_OK;
}

INT wifi_getRadioOperatingFrequencyBand(INT radioIndex, CHAR *output_string)
{
    static const char *bands[] = {"2.4GHz", "5GHz", "6GHz"};
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", bands[radioIndex]);
    return RETURN_OK;
}

INT wifi_getRadioSupportedStandards(INT radioIndex, CHAR *output_string)
{
    static const char *stds[] = {"b,g,n", "n,ac", "ax"};
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", stds[radioIndex]);
    return RETURN_OK;
}

INT wifi_getRadioStandard(INT radioIndex, CHAR *output_string,
                          BOOL *gOnly, BOOL *nOnly, BOOL *acOnly)
{
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", g_radio[radioIndex].standard);
    if (gOnly)  *gOnly  = FALSE;
    if (nOnly)  *nOnly  = (radioIndex == 0);
    if (acOnly) *acOnly = FALSE;
    return RETURN_OK;
}

INT wifi_setRadioChannelMode(INT radioIndex, CHAR *channelMode,
                             BOOL gOnlyFlag, BOOL nOnlyFlag, BOOL acOnlyFlag)
{
    if (!valid_radio(radioIndex) || !channelMode) return RETURN_ERR;
    snprintf(g_radio[radioIndex].standard, sizeof(g_radio[0].standard), "%s", channelMode);
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Country code                                                       */
/* ------------------------------------------------------------------ */
INT wifi_getRadioCountryCode(INT radioIndex, CHAR *output_string)
{
    if (!output_string) return RETURN_ERR;
    int r = valid_radio(radioIndex) ? radioIndex : 0;
    snprintf(output_string, 64, "%s", g_radio[r].countryCode);
    return RETURN_OK;
}

INT wifi_setRadioCountryCode(INT radioIndex, CHAR *CountryCode)
{
    if (!valid_radio(radioIndex) || !CountryCode) return RETURN_ERR;
    snprintf(g_radio[radioIndex].countryCode,
             sizeof(g_radio[0].countryCode), "%s", CountryCode);
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Channel                                                            */
/* ------------------------------------------------------------------ */
INT wifi_getRadioPossibleChannels(INT radioIndex, CHAR *output_string)
{
    static const char *chans[] = {"1-11", "36,40,44,48,149,153,157,161", "1-233"};
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", chans[radioIndex]);
    return RETURN_OK;
}

INT wifi_getRadioChannelsInUse(INT radioIndex, CHAR *output_string)
{
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 256, "%lu", (unsigned long)g_radio[radioIndex].channel);
    return RETURN_OK;
}

INT wifi_getRadioChannel(INT radioIndex, ULONG *output_ulong)
{
    if (!output_ulong || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_ulong = g_radio[radioIndex].channel;
    return RETURN_OK;
}

INT wifi_setRadioChannel(INT radioIndex, ULONG channel)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].channel = channel;
    return RETURN_OK;
}

INT wifi_setRadioAutoChannelEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].autoChannel = enable;
    return RETURN_OK;
}

INT wifi_getRadioAutoChannelEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].autoChannel;
    return RETURN_OK;
}

INT wifi_getRadioAutoChannelRefreshPeriodSupported(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool) return RETURN_ERR;
    *output_bool = TRUE;
    return RETURN_OK;
}

INT wifi_getRadioAutoChannelRefreshPeriod(INT radioIndex, ULONG *output_ulong)
{
    if (!output_ulong || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_ulong = g_radio[radioIndex].autoChRefreshPeriod;
    return RETURN_OK;
}

INT wifi_setRadioDfsRefreshPeriod(INT radioIndex, ULONG seconds)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].dfsPeriod = seconds;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Channel bandwidth / extension                                      */
/* ------------------------------------------------------------------ */
INT wifi_getRadioOperatingChannelBandwidth(INT radioIndex, CHAR *output_string)
{
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", g_radio[radioIndex].channelBandwidth);
    return RETURN_OK;
}

INT wifi_setRadioOperatingChannelBandwidth(INT radioIndex, CHAR *bandwidth)
{
    if (!valid_radio(radioIndex) || !bandwidth) return RETURN_ERR;
    snprintf(g_radio[radioIndex].channelBandwidth,
             sizeof(g_radio[0].channelBandwidth), "%s", bandwidth);
    return RETURN_OK;
}

INT wifi_getRadioExtChannel(INT radioIndex, CHAR *output_string)
{
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", g_radio[radioIndex].extChannel);
    return RETURN_OK;
}

INT wifi_setRadioExtChannel(INT radioIndex, CHAR *string)
{
    if (!valid_radio(radioIndex) || !string) return RETURN_ERR;
    snprintf(g_radio[radioIndex].extChannel,
             sizeof(g_radio[0].extChannel), "%s", string);
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Guard interval                                                     */
/* ------------------------------------------------------------------ */
INT wifi_getRadioGuardInterval(INT radioIndex, CHAR *output_string)
{
    if (!output_string || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", g_radio[radioIndex].guardInterval);
    return RETURN_OK;
}

INT wifi_setRadioGuardInterval(INT radioIndex, CHAR *string)
{
    if (!valid_radio(radioIndex) || !string) return RETURN_ERR;
    snprintf(g_radio[radioIndex].guardInterval,
             sizeof(g_radio[0].guardInterval), "%s", string);
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  MCS                                                                */
/* ------------------------------------------------------------------ */
INT wifi_getRadioMCS(INT radioIndex, INT *output_int)
{
    if (!output_int || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_int = g_radio[radioIndex].mcs;
    return RETURN_OK;
}

INT wifi_setRadioMCS(INT radioIndex, INT MCS)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].mcs = MCS;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Transmit power                                                     */
/* ------------------------------------------------------------------ */
INT wifi_getRadioTransmitPower(INT radioIndex, ULONG *output_ulong)
{
    if (!output_ulong || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_ulong = g_radio[radioIndex].transmitPower;
    return RETURN_OK;
}

INT wifi_setRadioTransmitPower(INT radioIndex, ULONG TransmitPower)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].transmitPower = TransmitPower;
    return RETURN_OK;
}

INT wifi_getRadioPercentageTransmitPower(INT radioIndex, ULONG *output_ulong)
{
    if (!output_ulong || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_ulong = g_radio[radioIndex].transmitPower;
    return RETURN_OK;
}

INT wifi_getRadioTransmitPowerSupported(INT radioIndex, CHAR *output_list)
{
    if (!output_list) return RETURN_ERR;
    snprintf(output_list, 64, "25,50,75,100");
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  IEEE 802.11h                                                       */
/* ------------------------------------------------------------------ */
INT wifi_getRadioIEEE80211hSupported(INT radioIndex, BOOL *Supported)
{
    if (!Supported) return RETURN_ERR;
    *Supported = (radioIndex == 1); /* 5GHz supports it */
    return RETURN_OK;
}

INT wifi_getRadioIEEE80211hEnabled(INT radioIndex, BOOL *enable)
{
    if (!enable || !valid_radio(radioIndex)) return RETURN_ERR;
    *enable = g_radio[radioIndex].ieee80211hEnabled;
    return RETURN_OK;
}

INT wifi_setRadioIEEE80211hEnabled(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].ieee80211hEnabled = enable;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Carrier sense                                                      */
/* ------------------------------------------------------------------ */
INT wifi_getRadioCarrierSenseThresholdRange(INT radioIndex, INT *output)
{
    if (!output) return RETURN_ERR;
    *output = -95;
    return RETURN_OK;
}

INT wifi_getRadioCarrierSenseThresholdInUse(INT radioIndex, INT *output)
{
    if (!output || !valid_radio(radioIndex)) return RETURN_ERR;
    *output = g_radio[radioIndex].carrierSenseThreshold;
    return RETURN_OK;
}

INT wifi_setRadioCarrierSenseThresholdInUse(INT radioIndex, INT threshold)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].carrierSenseThreshold = threshold;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Beacon period                                                      */
/* ------------------------------------------------------------------ */
INT wifi_getRadioBeaconPeriod(INT radioIndex, UINT *output)
{
    if (!output || !valid_radio(radioIndex)) return RETURN_ERR;
    *output = g_radio[radioIndex].beaconPeriod;
    return RETURN_OK;
}

INT wifi_setRadioBeaconPeriod(INT radioIndex, UINT BeaconPeriod)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].beaconPeriod = BeaconPeriod;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Data transmit rates                                                */
/* ------------------------------------------------------------------ */
INT wifi_getRadioBasicDataTransmitRates(INT radioIndex, CHAR *output)
{
    if (!output || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output, 256, "%s", g_radio[radioIndex].basicDataRates);
    return RETURN_OK;
}

INT wifi_setRadioBasicDataTransmitRates(INT radioIndex, CHAR *TransmitRates)
{
    if (!valid_radio(radioIndex) || !TransmitRates) return RETURN_ERR;
    snprintf(g_radio[radioIndex].basicDataRates,
             sizeof(g_radio[0].basicDataRates), "%s", TransmitRates);
    return RETURN_OK;
}

INT wifi_getRadioSupportedDataTransmitRates(INT wlanIndex, CHAR *output)
{
    if (!output) return RETURN_ERR;
    snprintf(output, 256, "1,2,5.5,6,9,11,12,18,24,36,48,54");
    return RETURN_OK;
}

INT wifi_getRadioOperationalDataTransmitRates(INT wlanIndex, CHAR *output)
{
    if (!output || !valid_radio(wlanIndex)) return RETURN_ERR;
    snprintf(output, 256, "%s", g_radio[wlanIndex].operDataRates);
    return RETURN_OK;
}

INT wifi_setRadioOperationalDataTransmitRates(INT wlanIndex, CHAR *output)
{
    if (!valid_radio(wlanIndex) || !output) return RETURN_ERR;
    snprintf(g_radio[wlanIndex].operDataRates,
             sizeof(g_radio[0].operDataRates), "%s", output);
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Traffic statistics                                                 */
/* ------------------------------------------------------------------ */
INT wifi_getRadioTrafficStats2(INT radioIndex, wifi_radioTrafficStats2_t *output_struct)
{
    if (!output_struct) return RETURN_ERR;
    memset(output_struct, 0, sizeof(*output_struct));
    return RETURN_OK;
}

INT wifi_setRadioTrafficStatsMeasure(INT radioIndex, wifi_radioTrafficStatsMeasure_t *input_struct)
{
    if (!input_struct || !valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].trafficMeasure = *input_struct;
    return RETURN_OK;
}

INT wifi_setRadioTrafficStatsRadioStatisticsEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].statsRadioEnable = enable;
    return RETURN_OK;
}

INT wifi_getRadioStatsReceivedSignalLevel(INT radioIndex, INT signalIndex, INT *SignalLevel)
{
    if (!SignalLevel) return RETURN_ERR;
    *SignalLevel = -70;
    return RETURN_OK;
}

INT wifi_getRadioBandUtilization(INT radioIndex, INT *output_percentage)
{
    if (!output_percentage || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_percentage = g_radio[radioIndex].bandUtilization;
    return RETURN_OK;
}

INT wifi_getRadioWifiTrafficStats(INT radioIndex, wifi_radioTrafficStats_t *output_struct)
{
    if (!output_struct) return RETURN_ERR;
    memset(output_struct, 0, sizeof(*output_struct));
    return RETURN_OK;
}

INT wifi_getSSIDTrafficStats2(INT ssidIndex, wifi_ssidTrafficStats2_t *output_struct)
{
    if (!output_struct) return RETURN_ERR;
    memset(output_struct, 0, sizeof(*output_struct));
    return RETURN_OK;
}

INT wifi_getBasicTrafficStats(INT apIndex, wifi_basicTrafficStats_t *output_struct)
{
    if (!output_struct) return RETURN_ERR;
    memset(output_struct, 0, sizeof(*output_struct));
    return RETURN_OK;
}

INT wifi_getWifiTrafficStats(INT apIndex, wifi_trafficStats_t *output_struct)
{
    if (!output_struct) return RETURN_ERR;
    memset(output_struct, 0, sizeof(*output_struct));
    return RETURN_OK;
}

INT wifi_getSSIDTrafficStats(INT apIndex, wifi_ssidTrafficStats_t *output_struct)
{
    if (!output_struct) return RETURN_ERR;
    memset(output_struct, 0, sizeof(*output_struct));
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  DCS / DFS                                                          */
/* ------------------------------------------------------------------ */
INT wifi_getRadioDCSSupported(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool) return RETURN_ERR;
    *output_bool = FALSE;
    return RETURN_OK;
}

INT wifi_getRadioDCSEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].dcsEnable;
    return RETURN_OK;
}

INT wifi_setRadioDCSEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].dcsEnable = enable;
    return RETURN_OK;
}

INT wifi_getRadioDfsSupport(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool) return RETURN_ERR;
    *output_bool = (radioIndex == 1);
    return RETURN_OK;
}

INT wifi_getRadioDfsEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].dfsEnable;
    return RETURN_OK;
}

INT wifi_setRadioDfsEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].dfsEnable = enable;
    return RETURN_OK;
}

INT wifi_getRadioDCSChannelPool(INT radioIndex, CHAR *output_pool)
{
    if (!output_pool || !valid_radio(radioIndex)) return RETURN_ERR;
    snprintf(output_pool, 256, "%s", g_radio[radioIndex].dcsChannelPool);
    return RETURN_OK;
}

INT wifi_setRadioDCSChannelPool(INT radioIndex, CHAR *pool)
{
    if (!valid_radio(radioIndex) || !pool) return RETURN_ERR;
    snprintf(g_radio[radioIndex].dcsChannelPool,
             sizeof(g_radio[0].dcsChannelPool), "%s", pool);
    return RETURN_OK;
}

INT wifi_getRadioDCSScanTime(INT radioIndex, INT *output_interval_seconds,
                             INT *output_dwell_milliseconds)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    if (output_interval_seconds) *output_interval_seconds = g_radio[radioIndex].dcsScanInterval;
    if (output_dwell_milliseconds) *output_dwell_milliseconds = g_radio[radioIndex].dcsScanDwell;
    return RETURN_OK;
}

INT wifi_setRadioDCSScanTime(INT radioIndex, INT interval_seconds, INT dwell_milliseconds)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].dcsScanInterval = interval_seconds;
    g_radio[radioIndex].dcsScanDwell    = dwell_milliseconds;
    return RETURN_OK;
}

INT wifi_getRadioExcludeDfs(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].excludeDfs;
    return RETURN_OK;
}

INT wifi_setRadioExcludeDfs(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].excludeDfs = enable;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Chain mask / STBC / AMSDU / misc radio                            */
/* ------------------------------------------------------------------ */
INT wifi_setRadioCtsProtectionEnable(INT apIndex, BOOL enable)    { return RETURN_OK; }
INT wifi_setRadioObssCoexistenceEnable(INT apIndex, BOOL enable)  { return RETURN_OK; }
INT wifi_setRadioFragmentationThreshold(INT apIndex, UINT threshold) { return RETURN_OK; }

INT wifi_setRadioSTBCEnable(INT radioIndex, BOOL STBC_Enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].stbcEnable = STBC_Enable;
    return RETURN_OK;
}

INT wifi_getRadioAMSDUEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].amsdueEnable;
    return RETURN_OK;
}

INT wifi_setRadioAMSDUEnable(INT radioIndex, BOOL amsduEnable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].amsdueEnable = amsduEnable;
    return RETURN_OK;
}

INT wifi_getRadioTxChainMask(INT radioIndex, INT *output_int)
{
    if (!output_int || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_int = g_radio[radioIndex].txChainMask;
    return RETURN_OK;
}

INT wifi_setRadioTxChainMask(INT radioIndex, INT numStreams)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].txChainMask = numStreams;
    return RETURN_OK;
}

INT wifi_getRadioRxChainMask(INT radioIndex, INT *output_int)
{
    if (!output_int || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_int = g_radio[radioIndex].rxChainMask;
    return RETURN_OK;
}

INT wifi_setRadioRxChainMask(INT radioIndex, INT numStreams)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].rxChainMask = numStreams;
    return RETURN_OK;
}

INT wifi_getRadioReverseDirectionGrantSupported(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool) return RETURN_ERR;
    *output_bool = TRUE;
    return RETURN_OK;
}

INT wifi_getRadioReverseDirectionGrantEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].rdgEnable;
    return RETURN_OK;
}

INT wifi_setRadioReverseDirectionGrantEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].rdgEnable = enable;
    return RETURN_OK;
}

INT wifi_getRadioDeclineBARequestEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].declineBARequest;
    return RETURN_OK;
}

INT wifi_setRadioDeclineBARequestEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].declineBARequest = enable;
    return RETURN_OK;
}

INT wifi_getRadioAutoBlockAckEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].autoBlockAck;
    return RETURN_OK;
}

INT wifi_setRadioAutoBlockAckEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].autoBlockAck = enable;
    return RETURN_OK;
}

INT wifi_getRadio11nGreenfieldSupported(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool) return RETURN_ERR;
    *output_bool = TRUE;
    return RETURN_OK;
}

INT wifi_getRadio11nGreenfieldEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].greenfieldEnable;
    return RETURN_OK;
}

INT wifi_setRadio11nGreenfieldEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].greenfieldEnable = enable;
    return RETURN_OK;
}

INT wifi_getRadioIGMPSnoopingEnable(INT radioIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_bool = g_radio[radioIndex].igmpSnooping;
    return RETURN_OK;
}

INT wifi_setRadioIGMPSnoopingEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].igmpSnooping = enable;
    return RETURN_OK;
}

INT wifi_setRadioStatsEnable(INT radioIndex, BOOL enable)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].statsEnable = enable;
    return RETURN_OK;
}

INT wifi_getRadioResetCount(INT radioIndex, ULONG *output_int)
{
    if (!output_int || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_int = g_radio[radioIndex].resetCount;
    return RETURN_OK;
}

INT wifi_getRadioUpTime(INT radioIndex, ULONG *output)
{
    if (!output || !valid_radio(radioIndex)) return RETURN_ERR;
    *output = (ULONG)time(NULL) - g_radio[radioIndex].uplTime;
    return RETURN_OK;
}

INT wifi_getRadioChannelWeights(INT radioIndex, ULONG *output_weights)
{
    if (!output_weights || !valid_radio(radioIndex)) return RETURN_ERR;
    *output_weights = g_radio[radioIndex].channelWeights;
    return RETURN_OK;
}

INT wifi_setRadioChannelWeights(INT radioIndex, const ULONG *output_weights)
{
    if (!output_weights || !valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].channelWeights = *output_weights;
    return RETURN_OK;
}

INT wifi_getRADIUSAcctEnable(INT band, BOOL *enable)
{
    if (!enable || !valid_radio(band)) return RETURN_ERR;
    *enable = g_radio[band].radiusAcctEnable;
    return RETURN_OK;
}

INT wifi_setRADIUSAcctEnable(INT band, BOOL enable)
{
    if (!valid_radio(band)) return RETURN_ERR;
    g_radio[band].radiusAcctEnable = enable;
    return RETURN_OK;
}

INT wifi_getAtmBandMWWWeight(INT band, CHAR *mwwWeight)
{
    if (!mwwWeight || !valid_radio(band)) return RETURN_ERR;
    snprintf(mwwWeight, 32, "%s", g_radio[band].atmMwwWeight);
    return RETURN_OK;
}

INT wifi_setAtmBandMWWWeight(INT band, CHAR *mwwWeight)
{
    if (!valid_radio(band) || !mwwWeight) return RETURN_ERR;
    snprintf(g_radio[band].atmMwwWeight, sizeof(g_radio[0].atmMwwWeight), "%s", mwwWeight);
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  SSID / AP basic                                                    */
/* ------------------------------------------------------------------ */
INT wifi_getSSIDRadioIndex(INT ssidIndex, INT *radioIndex)
{
    if (!radioIndex || !valid_ap(ssidIndex)) return RETURN_ERR;
    *radioIndex = g_ap[ssidIndex].radioIndex;
    return RETURN_OK;
}

INT wifi_getSSIDEnable(INT ssidIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_ap(ssidIndex)) return RETURN_ERR;
    *output_bool = g_ap[ssidIndex].ssidEnabled;
    return RETURN_OK;
}

INT wifi_setSSIDEnable(INT ssidIndex, BOOL enable)
{
    if (!valid_ap(ssidIndex)) return RETURN_ERR;
    g_ap[ssidIndex].ssidEnabled = enable;
    return RETURN_OK;
}

INT wifi_getSSIDStatus(INT ssidIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(ssidIndex)) return RETURN_ERR;
    snprintf(output_string, 64, g_ap[ssidIndex].ssidEnabled ? "Enabled" : "Disabled");
    return RETURN_OK;
}

INT wifi_getSSIDName(INT apIndex, CHAR *output)
{
    if (!output || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output, 64, "%s", g_ap[apIndex].ssid);
    return RETURN_OK;
}

INT wifi_setSSIDName(INT apIndex, CHAR *ssid_string)
{
    if (!valid_ap(apIndex) || !ssid_string) return RETURN_ERR;
    snprintf(g_ap[apIndex].ssid, sizeof(g_ap[0].ssid), "%s", ssid_string);
    return RETURN_OK;
}

INT wifi_getSSIDNameStatus(INT apIndex, CHAR *output_string)
{
    return wifi_getSSIDName(apIndex, output_string);
}

INT wifi_getBaseBSSID(INT ssidIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(ssidIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "00:11:22:33:%02x:%02x",
             (unsigned)(ssidIndex >> 4) & 0xff,
             (unsigned)(ssidIndex & 0x0f));
    return RETURN_OK;
}

INT wifi_getSSIDMACAddress(INT ssidIndex, CHAR *output_string)
{
    return wifi_getBaseBSSID(ssidIndex, output_string);
}

INT wifi_applySSIDSettings2(INT ssidIndex) { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  AP enable / status / name                                          */
/* ------------------------------------------------------------------ */
INT wifi_setApEnable(INT apIndex, BOOL enable)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].enabled = enable;
    return RETURN_OK;
}

INT wifi_getApEnable(INT apIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_ap(apIndex)) return RETURN_ERR;
    *output_bool = g_ap[apIndex].enabled;
    return RETURN_OK;
}

INT wifi_getApStatus(INT apIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output_string, 32, g_ap[apIndex].enabled ? "Up" : "Down");
    return RETURN_OK;
}

INT wifi_getApName(INT apIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "ap%d", apIndex);
    return RETURN_OK;
}

INT wifi_getIndexFromName(CHAR *inputSsidString, INT *ouput_int)
{
    int i;
    if (!inputSsidString || !ouput_int) return RETURN_ERR;
    for (i = 0; i < SIM_MAX_APS; i++) {
        if (strcmp(g_ap[i].ssid, inputSsidString) == 0) {
            *ouput_int = i;
            return RETURN_OK;
        }
    }
    return RETURN_ERR;
}

INT wifi_getApIndexFromName(CHAR *inputSsidString, INT *output_int)
{
    return wifi_getIndexFromName(inputSsidString, output_int);
}

INT wifi_getApRadioIndex(INT apIndex, INT *output_int)
{
    if (!output_int || !valid_ap(apIndex)) return RETURN_ERR;
    *output_int = g_ap[apIndex].radioIndex;
    return RETURN_OK;
}

INT wifi_setApRadioIndex(INT apIndex, INT radioIndex)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].radioIndex = radioIndex;
    return RETURN_OK;
}

INT wifi_getApNumDevicesAssociated(INT apIndex, ULONG *output_ulong)
{
    if (!output_ulong) return RETURN_ERR;
    *output_ulong = 0;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  SSID advertisement                                                 */
/* ------------------------------------------------------------------ */
INT wifi_getApSsidAdvertisementEnable(INT apIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_ap(apIndex)) return RETURN_ERR;
    *output_bool = g_ap[apIndex].ssidAdvertise;
    return RETURN_OK;
}

INT wifi_setApSsidAdvertisementEnable(INT apIndex, BOOL enable)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].ssidAdvertise = enable;
    return RETURN_OK;
}

INT wifi_pushSsidAdvertisementEnable(INT apIndex, BOOL enable)
{
    return wifi_setApSsidAdvertisementEnable(apIndex, enable);
}

/* ------------------------------------------------------------------ */
/*  Retry limit                                                        */
/* ------------------------------------------------------------------ */
INT wifi_getApRetryLimit(INT apIndex, UINT *output_uint)
{
    if (!output_uint || !valid_ap(apIndex)) return RETURN_ERR;
    *output_uint = g_ap[apIndex].retryLimit;
    return RETURN_OK;
}

INT wifi_setApRetryLimit(INT apIndex, UINT number)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].retryLimit = number;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  WMM                                                                */
/* ------------------------------------------------------------------ */
INT wifi_getApWMMCapability(INT apIndex, BOOL *output)
{
    if (!output) return RETURN_ERR;
    *output = TRUE;
    return RETURN_OK;
}

INT wifi_getApUAPSDCapability(INT apIndex, BOOL *output)
{
    if (!output) return RETURN_ERR;
    *output = TRUE;
    return RETURN_OK;
}

INT wifi_getApWmmEnable(INT apIndex, BOOL *output)
{
    if (!output || !valid_ap(apIndex)) return RETURN_ERR;
    *output = g_ap[apIndex].wmmEnable;
    return RETURN_OK;
}

INT wifi_setApWmmEnable(INT apIndex, BOOL enable)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].wmmEnable = enable;
    return RETURN_OK;
}

INT wifi_getApWmmUapsdEnable(INT apIndex, BOOL *output)
{
    if (!output || !valid_ap(apIndex)) return RETURN_ERR;
    *output = g_ap[apIndex].wmmUapsd;
    return RETURN_OK;
}

INT wifi_setApWmmUapsdEnable(INT apIndex, BOOL enable)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].wmmUapsd = enable;
    return RETURN_OK;
}

INT wifi_setApWmmOgAckPolicy(INT apIndex, INT class, BOOL ackPolicy) { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Isolation / max devices / watermark                               */
/* ------------------------------------------------------------------ */
INT wifi_getApIsolationEnable(INT apIndex, BOOL *output)
{
    if (!output || !valid_ap(apIndex)) return RETURN_ERR;
    *output = g_ap[apIndex].isolation;
    return RETURN_OK;
}

INT wifi_setApIsolationEnable(INT apIndex, BOOL enable)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].isolation = enable;
    return RETURN_OK;
}

INT wifi_getApMaxAssociatedDevices(INT apIndex, UINT *output_uint)
{
    if (!output_uint || !valid_ap(apIndex)) return RETURN_ERR;
    *output_uint = g_ap[apIndex].maxAssocDevices;
    return RETURN_OK;
}

INT wifi_setApMaxAssociatedDevices(INT apIndex, UINT number)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].maxAssocDevices = number;
    return RETURN_OK;
}

INT wifi_getApAssociatedDevicesHighWatermarkThreshold(INT apIndex, UINT *output_uint)
{
    if (!output_uint || !valid_ap(apIndex)) return RETURN_ERR;
    *output_uint = g_ap[apIndex].hwmThreshold;
    return RETURN_OK;
}

INT wifi_setApAssociatedDevicesHighWatermarkThreshold(INT apIndex, UINT Threshold)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].hwmThreshold = Threshold;
    return RETURN_OK;
}

INT wifi_getApAssociatedDevicesHighWatermarkThresholdReached(INT apIndex, UINT *output_uint)
{
    if (!output_uint || !valid_ap(apIndex)) return RETURN_ERR;
    *output_uint = g_ap[apIndex].hwmReached;
    return RETURN_OK;
}

INT wifi_getApAssociatedDevicesHighWatermark(INT apIndex, UINT *output_uint)
{
    if (!output_uint || !valid_ap(apIndex)) return RETURN_ERR;
    *output_uint = g_ap[apIndex].hwm;
    return RETURN_OK;
}

INT wifi_getApAssociatedDevicesHighWatermarkDate(INT apIndex, ULONG *output_in_seconds)
{
    if (!output_in_seconds || !valid_ap(apIndex)) return RETURN_ERR;
    *output_in_seconds = g_ap[apIndex].highWatermarkDate;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Security                                                           */
/* ------------------------------------------------------------------ */
INT wifi_getApSecurityModesSupported(INT apIndex, CHAR *output)
{
    if (!output) return RETURN_ERR;
    snprintf(output, 128, "None,WPA-Personal,WPA2-Personal,WPA-WPA2-Personal,WPA-Enterprise,WPA2-Enterprise");
    return RETURN_OK;
}

INT wifi_getApSecurityModeEnabled(INT apIndex, CHAR *output)
{
    if (!output || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output, 64, "%s", g_ap[apIndex].secModeEnabled);
    return RETURN_OK;
}

INT wifi_setApSecurityModeEnabled(INT apIndex, CHAR *encMode)
{
    if (!valid_ap(apIndex) || !encMode) return RETURN_ERR;
    snprintf(g_ap[apIndex].secModeEnabled,
             sizeof(g_ap[0].secModeEnabled), "%s", encMode);
    return RETURN_OK;
}

INT wifi_getApSecurityPreSharedKey(INT apIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output_string, 128, "%s", g_ap[apIndex].preSharedKey);
    return RETURN_OK;
}

INT wifi_setApSecurityPreSharedKey(INT apIndex, CHAR *preSharedKey)
{
    if (!valid_ap(apIndex) || !preSharedKey) return RETURN_ERR;
    snprintf(g_ap[apIndex].preSharedKey,
             sizeof(g_ap[0].preSharedKey), "%s", preSharedKey);
    return RETURN_OK;
}

INT wifi_getApSecurityKeyPassphrase(INT apIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output_string, 128, "%s", g_ap[apIndex].keyPassphrase);
    return RETURN_OK;
}

INT wifi_setApSecurityKeyPassphrase(INT apIndex, CHAR *passPhrase)
{
    if (!valid_ap(apIndex) || !passPhrase) return RETURN_ERR;
    snprintf(g_ap[apIndex].keyPassphrase,
             sizeof(g_ap[0].keyPassphrase), "%s", passPhrase);
    return RETURN_OK;
}

INT wifi_setApSecurityReset(INT apIndex) { return RETURN_OK; }

INT wifi_getApSecurityRadiusServer(INT apIndex, CHAR *IP_output, UINT *Port_output,
                                   CHAR *RadiusSecret_output)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (IP_output)   snprintf(IP_output, 64, "%s", g_ap[apIndex].radiusIP);
    if (Port_output) *Port_output = g_ap[apIndex].radiusPort;
    if (RadiusSecret_output) snprintf(RadiusSecret_output, 64, "%s", g_ap[apIndex].radiusSecret);
    return RETURN_OK;
}

INT wifi_setApSecurityRadiusServer(INT apIndex, CHAR *IPAddress, UINT port,
                                   CHAR *RadiusSecret)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (IPAddress)    snprintf(g_ap[apIndex].radiusIP, 64, "%s", IPAddress);
    g_ap[apIndex].radiusPort = port;
    if (RadiusSecret) snprintf(g_ap[apIndex].radiusSecret, 64, "%s", RadiusSecret);
    return RETURN_OK;
}

INT wifi_getApSecuritySecondaryRadiusServer(INT apIndex, CHAR *IP_output, UINT *Port_output,
                                            CHAR *RadiusSecret_output)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (IP_output)   snprintf(IP_output, 64, "%s", g_ap[apIndex].radiusIP2);
    if (Port_output) *Port_output = g_ap[apIndex].radiusPort2;
    if (RadiusSecret_output) snprintf(RadiusSecret_output, 64, "%s", g_ap[apIndex].radiusSecret2);
    return RETURN_OK;
}

INT wifi_setApSecuritySecondaryRadiusServer(INT apIndex, CHAR *IPAddress, UINT port,
                                            CHAR *RadiusSecret)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (IPAddress)    snprintf(g_ap[apIndex].radiusIP2, 64, "%s", IPAddress);
    g_ap[apIndex].radiusPort2 = port;
    if (RadiusSecret) snprintf(g_ap[apIndex].radiusSecret2, 64, "%s", RadiusSecret);
    return RETURN_OK;
}

INT wifi_getApSecurityRadiusSettings(INT apIndex, wifi_radius_setting_t *output)
{
    if (!output || !valid_ap(apIndex)) return RETURN_ERR;
    *output = g_ap[apIndex].radiusSettings;
    return RETURN_OK;
}

INT wifi_setApSecurityRadiusSettings(INT apIndex, wifi_radius_setting_t *input)
{
    if (!input || !valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].radiusSettings = *input;
    return RETURN_OK;
}

INT wifi_getApSecurityAcctServer(INT apIndex, CHAR *IP_output, UINT *Port_output,
                                 CHAR *AcctSecret_output)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (IP_output)   snprintf(IP_output, 64, "%s", g_ap[apIndex].acctIP);
    if (Port_output) *Port_output = g_ap[apIndex].acctPort;
    if (AcctSecret_output) snprintf(AcctSecret_output, 64, "%s", g_ap[apIndex].acctSecret);
    return RETURN_OK;
}

INT wifi_setApSecurityAcctServer(INT apIndex, CHAR *IPAddress, UINT port, CHAR *AcctSecret)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (IPAddress)   snprintf(g_ap[apIndex].acctIP, 64, "%s", IPAddress);
    g_ap[apIndex].acctPort = port;
    if (AcctSecret)  snprintf(g_ap[apIndex].acctSecret, 64, "%s", AcctSecret);
    return RETURN_OK;
}

INT wifi_getApSecuritySecondaryAcctServer(INT apIndex, CHAR *IP_output, UINT *Port_output,
                                          CHAR *AcctSecret_output)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (IP_output)   snprintf(IP_output, 64, "%s", g_ap[apIndex].acctIP2);
    if (Port_output) *Port_output = g_ap[apIndex].acctPort2;
    if (AcctSecret_output) snprintf(AcctSecret_output, 64, "%s", g_ap[apIndex].acctSecret2);
    return RETURN_OK;
}

INT wifi_setApSecuritySecondaryAcctServer(INT apIndex, CHAR *IPAddress, UINT port,
                                          CHAR *AcctSecret)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (IPAddress)   snprintf(g_ap[apIndex].acctIP2, 64, "%s", IPAddress);
    g_ap[apIndex].acctPort2 = port;
    if (AcctSecret)  snprintf(g_ap[apIndex].acctSecret2, 64, "%s", AcctSecret);
    return RETURN_OK;
}

INT wifi_getApSecurityMFPConfig(INT apIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output_string, 64, "%s", g_ap[apIndex].mfpConfig);
    return RETURN_OK;
}

INT wifi_setApSecurityMFPConfig(INT apIndex, CHAR *MfpConfig)
{
    if (!valid_ap(apIndex) || !MfpConfig) return RETURN_ERR;
    snprintf(g_ap[apIndex].mfpConfig, sizeof(g_ap[0].mfpConfig), "%s", MfpConfig);
    return RETURN_OK;
}

INT wifi_getApSecurityWpaRekeyInterval(INT apIndex, INT *output_int)
{
    if (!output_int || !valid_ap(apIndex)) return RETURN_ERR;
    *output_int = g_ap[apIndex].wpaRekeyInterval;
    return RETURN_OK;
}

INT wifi_setApSecurityWpaRekeyInterval(INT apIndex, INT rekeyInterval)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].wpaRekeyInterval = rekeyInterval;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  WPS                                                                */
/* ------------------------------------------------------------------ */
INT wifi_getApWpsEnable(INT apIndex, BOOL *output_bool)
{
    if (!output_bool || !valid_ap(apIndex)) return RETURN_ERR;
    *output_bool = g_ap[apIndex].wpsEnable;
    return RETURN_OK;
}

INT wifi_setApWpsEnable(INT apIndex, BOOL enableValue)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].wpsEnable = enableValue;
    return RETURN_OK;
}

INT wifi_getApWpsConfigMethodsSupported(INT apIndex, CHAR *output)
{
    if (!output) return RETURN_ERR;
    snprintf(output, 64, "PushButton,PIN");
    return RETURN_OK;
}

INT wifi_getApWpsConfigMethodsEnabled(INT apIndex, CHAR *output)
{
    if (!output || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output, 64, "%s", g_ap[apIndex].wpsConfigMethods);
    return RETURN_OK;
}

INT wifi_setApWpsConfigMethodsEnabled(INT apIndex, CHAR *methodString)
{
    if (!valid_ap(apIndex) || !methodString) return RETURN_ERR;
    snprintf(g_ap[apIndex].wpsConfigMethods,
             sizeof(g_ap[0].wpsConfigMethods), "%s", methodString);
    return RETURN_OK;
}

INT wifi_getApWpsDevicePIN(INT apIndex, ULONG *output_ulong)
{
    if (!output_ulong || !valid_ap(apIndex)) return RETURN_ERR;
    *output_ulong = g_ap[apIndex].wpsPin;
    return RETURN_OK;
}

INT wifi_setApWpsDevicePIN(INT apIndex, ULONG pin)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].wpsPin = pin;
    return RETURN_OK;
}

INT wifi_getApWpsConfigurationState(INT apIndex, CHAR *output_string)
{
    if (!output_string) return RETURN_ERR;
    snprintf(output_string, 64, "Not configured");
    return RETURN_OK;
}

INT wifi_setApWpsEnrolleePin(INT apIndex, CHAR *pin)    { return RETURN_OK; }
INT wifi_setApWpsButtonPush(INT apIndex)                { return RETURN_OK; }
INT wifi_cancelApWPS(INT apIndex)                       { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  ACL                                                                */
/* ------------------------------------------------------------------ */
INT wifi_getApMacAddressControlMode(INT apIndex, INT *output_filterMode)
{
    if (!output_filterMode || !valid_ap(apIndex)) return RETURN_ERR;
    *output_filterMode = g_ap[apIndex].aclFilterMode;
    return RETURN_OK;
}

INT wifi_setApMacAddressControlMode(INT apIndex, INT filterMode)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].aclFilterMode = filterMode;
    return RETURN_OK;
}

INT wifi_getApAclDevices(INT apIndex, CHAR *macArray, UINT buf_size)
{
    if (!macArray || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(macArray, buf_size, "%s", g_ap[apIndex].aclDevices);
    return RETURN_OK;
}

INT wifi_addApAclDevice(INT apIndex, CHAR *DeviceMacAddress)
{
    if (!valid_ap(apIndex) || !DeviceMacAddress) return RETURN_ERR;
    /* append if not duplicate */
    if (!strstr(g_ap[apIndex].aclDevices, DeviceMacAddress)) {
        if (g_ap[apIndex].aclDevices[0] != '\0') {
            strncat(g_ap[apIndex].aclDevices, "\n",
                    sizeof(g_ap[0].aclDevices) - strlen(g_ap[apIndex].aclDevices) - 1);
        }
        strncat(g_ap[apIndex].aclDevices, DeviceMacAddress,
                sizeof(g_ap[0].aclDevices) - strlen(g_ap[apIndex].aclDevices) - 1);
        g_ap[apIndex].aclDeviceNum++;
    }
    return RETURN_OK;
}

INT wifi_delApAclDevice(INT apIndex, CHAR *DeviceMacAddress)
{
    if (!valid_ap(apIndex) || !DeviceMacAddress) return RETURN_ERR;
    char *p = strstr(g_ap[apIndex].aclDevices, DeviceMacAddress);
    if (p) {
        size_t len = strlen(DeviceMacAddress);
        if (*(p + len) == '\n') len++;
        memmove(p, p + len, strlen(p + len) + 1);
        if (g_ap[apIndex].aclDeviceNum > 0) g_ap[apIndex].aclDeviceNum--;
    }
    return RETURN_OK;
}

INT wifi_delApAclDevices(INT apIndex)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].aclDevices[0] = '\0';
    g_ap[apIndex].aclDeviceNum  = 0;
    return RETURN_OK;
}

INT wifi_getApAclDeviceNum(INT apIndex, UINT *output_uint)
{
    if (!output_uint || !valid_ap(apIndex)) return RETURN_ERR;
    *output_uint = g_ap[apIndex].aclDeviceNum;
    return RETURN_OK;
}

INT wifi_kickApAclAssociatedDevices(INT apIndex, BOOL enable) { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Kick / devices associated                                          */
/* ------------------------------------------------------------------ */
INT wifi_getApDevicesAssociated(INT apIndex, CHAR *macArray, UINT buf_size)
{
    if (!macArray) return RETURN_ERR;
    macArray[0] = '\0';
    return RETURN_OK;
}

INT wifi_kickApAssociatedDevice(INT apIndex, CHAR *client_mac) { return RETURN_OK; }
INT wifi_kickAssociatedDevice(INT apIndex, wifi_device_t *device) { return RETURN_OK; }

INT wifi_getAllAssociatedDeviceDetail(INT apIndex, ULONG *output_ulong,
                                     wifi_device_t **output_struct)
{
    if (output_ulong) *output_ulong = 0;
    if (output_struct) *output_struct = NULL;
    return RETURN_OK;
}

INT wifi_getAssociatedDeviceDetail(INT apIndex, INT devIndex,
                                   wifi_device_t *output_struct)
{
    if (!output_struct) return RETURN_ERR;
    memset(output_struct, 0, sizeof(*output_struct));
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  VLAN / bridge                                                      */
/* ------------------------------------------------------------------ */
INT wifi_setApVlanEnable(INT apIndex, BOOL VlanEnabled) { return RETURN_OK; }

INT wifi_getApVlanID(INT apIndex, INT *output_int)
{
    if (!output_int || !valid_ap(apIndex)) return RETURN_ERR;
    *output_int = g_ap[apIndex].vlanId;
    return RETURN_OK;
}

INT wifi_setApVlanID(INT apIndex, INT vlanId)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].vlanId = vlanId;
    return RETURN_OK;
}

INT wifi_getApBridgeInfo(INT index, CHAR *bridgeName, CHAR *IP, CHAR *subnet)
{
    if (!valid_ap(index)) return RETURN_ERR;
    if (bridgeName) snprintf(bridgeName, 32, "%s", g_ap[index].bridgeName);
    if (IP)         snprintf(IP,         32, "%s", g_ap[index].bridgeIP);
    if (subnet)     snprintf(subnet,     32, "%s", g_ap[index].bridgeSubnet);
    return RETURN_OK;
}

INT wifi_setApBridgeInfo(INT apIndex, CHAR *bridgeName, CHAR *IP, CHAR *subnet)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    if (bridgeName) snprintf(g_ap[apIndex].bridgeName, 32, "%s", bridgeName);
    if (IP)         snprintf(g_ap[apIndex].bridgeIP,   32, "%s", IP);
    if (subnet)     snprintf(g_ap[apIndex].bridgeSubnet, 32, "%s", subnet);
    return RETURN_OK;
}

INT wifi_resetApVlanCfg(INT apIndex) { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Beacon / DTIM                                                      */
/* ------------------------------------------------------------------ */
INT wifi_getApBeaconType(INT apIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output_string, 32, "%s", g_ap[apIndex].beaconType);
    return RETURN_OK;
}

INT wifi_setApBeaconType(INT apIndex, CHAR *beaconTypeString)
{
    if (!valid_ap(apIndex) || !beaconTypeString) return RETURN_ERR;
    snprintf(g_ap[apIndex].beaconType, sizeof(g_ap[0].beaconType), "%s", beaconTypeString);
    return RETURN_OK;
}

INT wifi_setApBeaconInterval(INT apIndex, INT beaconInterval)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].beaconInterval = beaconInterval;
    return RETURN_OK;
}

INT wifi_setApBeaconRate(INT radioIndex, CHAR *beaconRate)
{
    if (!valid_ap(radioIndex) || !beaconRate) return RETURN_ERR;
    snprintf(g_ap[radioIndex].beaconRate, sizeof(g_ap[0].beaconRate), "%s", beaconRate);
    return RETURN_OK;
}

INT wifi_getApBeaconRate(INT apIndex, CHAR *output_string) /* alias used by CLI */
{
    if (!output_string || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output_string, 32, "%s", g_ap[apIndex].beaconRate);
    return RETURN_OK;
}

INT wifi_setApDTIMInterval(INT apIndex, INT dtimInterval)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].dtimInterval = dtimInterval;
    return RETURN_OK;
}

INT wifi_setDTIMInterval(INT apIndex, INT dtimInterval)
{
    return wifi_setApDTIMInterval(apIndex, dtimInterval);
}

/* ------------------------------------------------------------------ */
/*  RTS threshold                                                      */
/* ------------------------------------------------------------------ */
INT wifi_getApRtsThresholdSupported(INT apIndex, BOOL *output_bool)
{
    if (!output_bool) return RETURN_ERR;
    *output_bool = TRUE;
    return RETURN_OK;
}

INT wifi_setApRtsThreshold(INT apIndex, UINT threshold) { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Encryption mode                                                    */
/* ------------------------------------------------------------------ */
INT wifi_getApWpaEncryptionMode(INT apIndex, CHAR *output_string)
{
    if (!output_string || !valid_ap(apIndex)) return RETURN_ERR;
    snprintf(output_string, 32, "%s", g_ap[apIndex].wpaEncMode);
    return RETURN_OK;
}

INT wifi_setApWpaEncryptionMode(INT apIndex, CHAR *encMode)
{
    if (!valid_ap(apIndex) || !encMode) return RETURN_ERR;
    snprintf(g_ap[apIndex].wpaEncMode, sizeof(g_ap[0].wpaEncMode), "%s", encMode);
    return RETURN_OK;
}

INT wifi_removeApSecVaribles(INT apIndex)   { return RETURN_OK; }
INT wifi_disableApEncryption(INT apIndex)   { return RETURN_OK; }
INT wifi_setApAuthMode(INT apIndex, INT mode) { return RETURN_OK; }
INT wifi_setApBasicAuthenticationMode(INT apIndex, CHAR *authMode) { return RETURN_OK; }
INT wifi_getApBasicAuthenticationMode(INT apIndex, CHAR *authMode)
{
    if (!authMode) return RETURN_ERR;
    snprintf(authMode, 32, "None");
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Management frame power                                             */
/* ------------------------------------------------------------------ */
INT wifi_getApManagementFramePowerControl(INT apIndex, INT *output_dBm)
{
    if (!output_dBm || !valid_ap(apIndex)) return RETURN_ERR;
    *output_dBm = g_ap[apIndex].mgmtPowerControl;
    return RETURN_OK;
}

INT wifi_setApManagementFramePowerControl(INT apIndex, INT dBm)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].mgmtPowerControl = dBm;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  BSS Transition / Neighbor report                                   */
/* ------------------------------------------------------------------ */
INT wifi_setBSSTransitionActivation(UINT apIndex, BOOL activate)
{
    if (!valid_ap((INT)apIndex)) return RETURN_ERR;
    g_ap[apIndex].bssTransitionActivate = activate;
    return RETURN_OK;
}

INT wifi_getBSSTransitionActivation(UINT apIndex, BOOL *activate)
{
    if (!activate || !valid_ap((INT)apIndex)) return RETURN_ERR;
    *activate = g_ap[apIndex].bssTransitionActivate;
    return RETURN_OK;
}

INT wifi_setNeighborReportActivation(UINT apIndex, BOOL activate)
{
    if (!valid_ap((INT)apIndex)) return RETURN_ERR;
    g_ap[apIndex].neighborReportActivate = activate;
    return RETURN_OK;
}

INT wifi_getNeighborReportActivation(UINT apIndex, BOOL *activate)
{
    if (!activate || !valid_ap((INT)apIndex)) return RETURN_ERR;
    *activate = g_ap[apIndex].neighborReportActivate;
    return RETURN_OK;
}

INT wifi_setApCsaDeauth(INT apIndex, INT mode)
{
    if (!valid_ap(apIndex)) return RETURN_ERR;
    g_ap[apIndex].csaDeauth = mode;
    return RETURN_OK;
}

INT wifi_setApScanFilter(INT apIndex, INT mode, CHAR *essid) { return RETURN_OK; }
INT wifi_setBTMRequest(UINT apIndex, CHAR *peerMac, wifi_BTMRequest_t *request)  { return RETURN_OK; }
INT wifi_setRMBeaconRequest(UINT apIndex, CHAR *peer, wifi_BeaconRequest_t *in_request, UCHAR *out_DialogToken) { return RETURN_OK; }
INT wifi_startNeighborScan(INT apIndex, wifi_neighborScanMode_t scan_mode, INT dwell_time, UINT chan_num, UINT *chan_list) { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Associated device diagnostics (empty -- no simulated clients)      */
/* ------------------------------------------------------------------ */
INT wifi_getApAssociatedDeviceDiagnosticResult(INT apIndex,
    wifi_associated_dev_t **associated_dev_array, UINT *output_array_size)
{
    if (associated_dev_array) *associated_dev_array = NULL;
    if (output_array_size)    *output_array_size    = 0;
    return RETURN_OK;
}

INT wifi_getApAssociatedDeviceDiagnosticResult2(INT apIndex,
    wifi_associated_dev2_t **associated_dev_array, UINT *output_array_size)
{
    if (associated_dev_array) *associated_dev_array = NULL;
    if (output_array_size)    *output_array_size    = 0;
    return RETURN_OK;
}

INT wifi_getApAssociatedDeviceDiagnosticResult3(INT apIndex,
    wifi_associated_dev3_t **associated_dev_array, UINT *output_array_size)
{
    if (associated_dev_array) *associated_dev_array = NULL;
    if (output_array_size)    *output_array_size    = 0;
    return RETURN_OK;
}

INT wifi_getApInactiveAssociatedDeviceDiagnosticResult(char *filename,
    wifi_associated_dev3_t **associated_dev_array, UINT *output_array_size)
{
    if (associated_dev_array) *associated_dev_array = NULL;
    if (output_array_size)    *output_array_size    = 0;
    return RETURN_OK;
}

INT wifi_getApAssociatedClientDiagnosticResult(INT apIndex, char *mac_addr,
    wifi_associated_dev3_t *dev_conn)
{
    if (!dev_conn) return RETURN_ERR;
    memset(dev_conn, 0, sizeof(*dev_conn));
    return RETURN_OK;
}

INT wifi_getApAssociatedDeviceStats(INT apIndex, mac_address_t *clientMacAddress,
    wifi_associated_dev_stats_t *associated_dev_stats, ULLONG *handle)
{
    if (!associated_dev_stats) return RETURN_ERR;
    memset(associated_dev_stats, 0, sizeof(*associated_dev_stats));
    return RETURN_OK;
}

INT wifi_getApAssociatedDeviceRxStatsResult(INT radioIndex, mac_address_t *clientMacAddress,
    wifi_associated_dev_rate_info_rx_stats_t **stats_array, UINT *output_array_size, ULLONG *handle)
{
    if (stats_array)        *stats_array        = NULL;
    if (output_array_size)  *output_array_size  = 0;
    return RETURN_OK;
}

INT wifi_getApAssociatedDeviceTxStatsResult(INT radioIndex, mac_address_t *clientMacAddress,
    wifi_associated_dev_rate_info_tx_stats_t **stats_array, UINT *output_array_size, ULLONG *handle)
{
    if (stats_array)        *stats_array        = NULL;
    if (output_array_size)  *output_array_size  = 0;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Neighbor WiFi scan results                                         */
/* ------------------------------------------------------------------ */
INT wifi_getNeighboringWiFiDiagnosticResult2(INT radioIndex,
    wifi_neighbor_ap2_t **neighbor_ap_array, UINT *output_array_size)
{
    if (neighbor_ap_array) *neighbor_ap_array = NULL;
    if (output_array_size) *output_array_size = 0;
    return RETURN_OK;
}

INT wifi_getNeighboringWiFiDiagnosticResult(wifi_neighbor_ap_t **neighbor_ap_array,
    UINT *output_array_size)
{
    if (neighbor_ap_array) *neighbor_ap_array = NULL;
    if (output_array_size) *output_array_size = 0;
    return RETURN_OK;
}

INT wifi_getNeighboringWiFiStatus(INT radio_index,
    wifi_neighbor_ap2_t **neighbor_ap_array, UINT *output_array_size)
{
    if (neighbor_ap_array) *neighbor_ap_array = NULL;
    if (output_array_size) *output_array_size = 0;
    return RETURN_OK;
}

INT wifi_getRadioChannelStats(INT radioIndex,
    wifi_channelStats_t *input_output_channelStats_array, INT array_size)
{
    if (input_output_channelStats_array && array_size > 0)
        memset(input_output_channelStats_array, 0,
               (size_t)array_size * sizeof(*input_output_channelStats_array));
    return RETURN_OK;
}

INT wifi_getRadioChannels(INT radioIndex, wifi_channelMap_t *outputMap, INT outputMapSize)
{
    if (!outputMap || outputMapSize <= 0) return RETURN_ERR;
    memset(outputMap, 0, (size_t)outputMapSize * sizeof(*outputMap));
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Band steering                                                      */
/* ------------------------------------------------------------------ */
INT wifi_getBandSteeringCapability(BOOL *support)
{
    if (!support) return RETURN_ERR;
    *support = TRUE;
    return RETURN_OK;
}

INT wifi_getBandSteeringEnable(BOOL *enable)
{
    if (!enable) return RETURN_ERR;
    *enable = g_bsEnable;
    return RETURN_OK;
}

INT wifi_setBandSteeringEnable(BOOL enable)
{
    g_bsEnable = enable;
    return RETURN_OK;
}

INT wifi_getBandSteeringApGroup(char *output_ApGroup)
{
    if (!output_ApGroup) return RETURN_ERR;
    snprintf(output_ApGroup, 256, "%s", g_bsApGroup);
    return RETURN_OK;
}

INT wifi_setBandSteeringApGroup(char *ApGroup)
{
    if (!ApGroup) return RETURN_ERR;
    snprintf(g_bsApGroup, sizeof(g_bsApGroup), "%s", ApGroup);
    return RETURN_OK;
}

INT wifi_getBandSteeringBandUtilizationThreshold(INT radioIndex, INT *pBuThreshold)
{
    if (!pBuThreshold || !valid_radio(radioIndex)) return RETURN_ERR;
    *pBuThreshold = g_radio[radioIndex].buThreshold;
    return RETURN_OK;
}

INT wifi_setBandSteeringBandUtilizationThreshold(INT radioIndex, INT buThreshold)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].buThreshold = buThreshold;
    return RETURN_OK;
}

INT wifi_getBandSteeringRSSIThreshold(INT radioIndex, INT *pRssiThreshold)
{
    if (!pRssiThreshold || !valid_radio(radioIndex)) return RETURN_ERR;
    *pRssiThreshold = g_radio[radioIndex].rssiThreshold;
    return RETURN_OK;
}

INT wifi_setBandSteeringRSSIThreshold(INT radioIndex, INT rssiThreshold)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].rssiThreshold = rssiThreshold;
    return RETURN_OK;
}

INT wifi_getBandSteeringPhyRateThreshold(INT radioIndex, INT *pPrThreshold)
{
    if (!pPrThreshold || !valid_radio(radioIndex)) return RETURN_ERR;
    *pPrThreshold = g_radio[radioIndex].phyRateThreshold;
    return RETURN_OK;
}

INT wifi_setBandSteeringPhyRateThreshold(INT radioIndex, INT prThreshold)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].phyRateThreshold = prThreshold;
    return RETURN_OK;
}

INT wifi_getBandSteeringOverloadInactiveTime(INT radioIndex, INT *pPrThreshold)
{
    if (!pPrThreshold || !valid_radio(radioIndex)) return RETURN_ERR;
    *pPrThreshold = g_radio[radioIndex].overloadInactiveTime;
    return RETURN_OK;
}

INT wifi_setBandSteeringOverloadInactiveTime(INT radioIndex, INT prThreshold)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].overloadInactiveTime = prThreshold;
    return RETURN_OK;
}

INT wifi_getBandSteeringIdleInactiveTime(INT radioIndex, INT *pPrThreshold)
{
    if (!pPrThreshold || !valid_radio(radioIndex)) return RETURN_ERR;
    *pPrThreshold = g_radio[radioIndex].idleInactiveTime;
    return RETURN_OK;
}

INT wifi_setBandSteeringIdleInactiveTime(INT radioIndex, INT prThreshold)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].idleInactiveTime = prThreshold;
    return RETURN_OK;
}

INT wifi_getBandSteeringLog(INT record_index, ULONG *pSteeringTime, CHAR *pClientMAC,
    INT *pSourceSSIDIndex, INT *pDestSSIDIndex, INT *pSteeringReason)
{
    return RETURN_ERR; /* no simulated steering events */
}

/* ------------------------------------------------------------------ */
/*  Steering (csm/OpenWRT style)                                       */
/* ------------------------------------------------------------------ */
INT wifi_steering_setGroup(UINT steeringgroupIndex, wifi_steering_apConfig_t *cfg_2,
                           wifi_steering_apConfig_t *cfg_5)             { return RETURN_OK; }
INT wifi_steering_clientSet(UINT steeringgroupIndex, INT apIndex,
    mac_address_t client_mac, wifi_steering_clientConfig_t *config)     { return RETURN_OK; }
INT wifi_steering_clientRemove(UINT steeringgroupIndex, INT apIndex,
    mac_address_t client_mac)                                           { return RETURN_OK; }
INT wifi_steering_clientMeasure(UINT steeringgroupIndex, INT apIndex,
    mac_address_t client_mac)                                           { return RETURN_OK; }
INT wifi_steering_clientDisconnect(UINT steeringgroupIndex, INT apIndex,
    mac_address_t client_mac, wifi_disconnectType_t type, UINT reason)  { return RETURN_OK; }
INT wifi_steering_eventRegister(wifi_steering_eventCB_t event_cb)
{
    (void)event_cb;
    return RETURN_OK;
}
INT wifi_steering_eventUnregister(void)                                 { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Push / apply helpers                                               */
/* ------------------------------------------------------------------ */
INT wifi_pushBridgeInfo(INT apIndex)                                    { return RETURN_OK; }
INT wifi_pushChannel(INT radioIndex, UINT channel)
{
    if (!valid_radio(radioIndex)) return RETURN_ERR;
    g_radio[radioIndex].channel = channel;
    return RETURN_OK;
}
INT wifi_pushRadioChannel2(INT radioIndex, UINT channel, UINT channel_width_MHz,
                           UINT csa_beacon_count)
{
    return wifi_pushChannel(radioIndex, channel);
}
INT wifi_pushChannelMode(INT radioIndex)                                { return RETURN_OK; }
INT wifi_pushDefaultValues(INT radioIndex)                              { return RETURN_OK; }
INT wifi_pushTxChainMask(INT radioIndex)                                { return RETURN_OK; }
INT wifi_pushRxChainMask(INT radioIndex)                                { return RETURN_OK; }
INT wifi_pushSSID(INT apIndex, CHAR *ssid)
{
    return wifi_setSSIDName(apIndex, ssid);
}
INT wifi_ifConfigUp(INT apIndex)                                        { return RETURN_OK; }
INT wifi_setLED(INT radioIndex, BOOL enable)                            { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Misc reads / writes                                                */
/* ------------------------------------------------------------------ */
INT wifi_switchBand(char *interface_name, INT radioIndex, char *freqBand) { return RETURN_OK; }
INT wifi_setPreferPrivateConnection(BOOL enable)                          { return RETURN_OK; }
INT wifi_setRadioAtmEnable(INT radioIndex, BOOL enable)                   { return RETURN_OK; }
INT wifi_setClientDetailedStatisticsEnable(INT radioIndex, BOOL enable)   { return RETURN_OK; }
INT wifi_setApRadiusTransportInterface(UINT RadiusInterface)              { return RETURN_OK; }
INT wifi_getSupportRatesBitmapControlFeature(BOOL *enable)
{
    if (!enable) return RETURN_ERR;
    *enable = FALSE;
    return RETURN_OK;
}
BOOL wifi_api_is_device_associated(int ap_index, char *mac)              { return FALSE; }

INT wifi_getVAPTelemetry(UINT apIndex, wifi_VAPTelemetry_t *telemetry)
{
    if (!telemetry) return RETURN_ERR;
    memset(telemetry, 0, sizeof(*telemetry));
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  DPP (all stubs)                                                    */
/* ------------------------------------------------------------------ */
INT wifi_dppInitiate(wifi_device_dpp_context_t *ctx)                    { return RETURN_OK; }
INT wifi_dppReconfigInitiate(wifi_device_dpp_context_t *ctx)            { return RETURN_OK; }
INT wifi_dppCancel(wifi_device_dpp_context_t *ctx)                      { return RETURN_OK; }
INT wifi_dppCreateReconfigContext(INT dppVapIndex, CHAR *PrivateReconfigAccessKey,
    void **reconf_ctx, char *reconf_pub_key)                            { return RETURN_OK; }
INT wifi_dppCreateCSignIntance(INT dppVapIndex, CHAR *PrivateSigningKey,
    void **csign_inst, unsigned char *sign_key_hash)                    { return RETURN_OK; }
INT wifi_dppSendAuthCnf(wifi_device_dpp_context_t *ctx)                 { return RETURN_OK; }
INT wifi_dppSendConfigResponse(wifi_device_dpp_context_t *ctx)          { return RETURN_OK; }
INT wifi_dppSendReconfigAuthCnf(wifi_device_dpp_context_t *ctx)         { return RETURN_OK; }
INT wifi_dpp_frame_received_callbacks_register(
    wifi_dppAuthResponse_callback_t dppAuthCallback,
    wifi_dppConfigRequest_callback_t dppConfigCallback,
    wifi_dppConfigResult_callback_t dppConfigResultCallback,
    wifi_dppReconfigAnnounce_callback_t dppReconfigAnnounceCallback,
    wifi_dppReconfigAuthResponse_callback_t dppReconfigAuthResponseCallback) { return RETURN_OK; }
INT wifi_dppStartReceivingTestFrame(unsigned char *sign_key_hash1,
    unsigned char *sign_key_hash2)                                      { return RETURN_OK; }
INT wifi_dppProcessAuthResponse(wifi_device_dpp_context_t *ctx)         { return RETURN_OK; }
INT wifi_dppProcessConfigRequest(wifi_device_dpp_context_t *ctx)        { return RETURN_OK; }
INT wifi_dppProcessConfigResult(wifi_device_dpp_context_t *ctx)         { return RETURN_OK; }
INT wifi_dppProcessReconfigAnnouncement(UCHAR *frame, UINT len,
    unsigned char *sign_key_hash)                                       { return RETURN_OK; }
INT wifi_dppProcessReconfigAuthResponse(wifi_device_dpp_context_t *ctx) { return RETURN_OK; }

/* ------------------------------------------------------------------ */
/*  Callback registrations                                             */
/* ------------------------------------------------------------------ */
void wifi_newApAssociatedDevice_callback_register(wifi_newApAssociatedDevice_callback callback_proc)
{
    g_newAssoc_cb = callback_proc;
}

void wifi_apDeAuthEvent_callback_register(wifi_apDeAuthEvent_callback callback_proc)
{
    g_deAuth_cb = callback_proc;
}

void wifi_apDisassociatedDevice_callback_register(wifi_apDisassociatedDevice_callback callback_proc)
{
    g_disassoc_cb = callback_proc;
}

INT wifi_chan_eventRegister(wifi_chan_eventCB_t eventCb)
{
    g_chanEvent_cb = eventCb;
    return RETURN_OK;
}

/* ------------------------------------------------------------------ */
/*  Misc deprecated / legacy                                           */
/* ------------------------------------------------------------------ */
void GetInterfaceName(char *interface_name, char *conf_file) { (void)interface_name; (void)conf_file; }

INT wifi_getRadioUpTime2(INT radioIndex, ULONG *output)
{
    return wifi_getRadioUpTime(radioIndex, output);
}

INT wifi_setSupportRatesBitmapEnable(INT radioIndex, BOOL enable)       { return RETURN_OK; }
