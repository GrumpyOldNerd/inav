/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option) any
 * later version.
 *
 * INAV is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of FITNESS FOR A PARTICULAR
 * PURPOSE. See the GNU General Public License for more details.
 */

// Differential thrust set in flight by LOGIC_CONDITION_OVERRIDE_DIFF_THRUST.
// Links the real flight/mixer.c and programming/logic_condition.c, so the tests
// run from the stored logic condition to motor[]. Everything else both files
// refer to is a stand-in for the linker.
//
// Common setup: idle 1150, so 1% of the throttle range is 8.5us. Throttle 1575 = 50%,
// full yaw, two outer motors with yaw weight +/-0.3 and two inner ones with +/-0.15.
// A positive yaw input slows down the motors with a positive weight.
//
// Expected values are worked out by hand from the rule in docs/Mixer.md.

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <random>

extern "C" {
    #include "platform.h"

    #include "common/axis.h"
    #include "common/maths.h"

    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"

    #include "drivers/vtx_common.h"

    #include "fc/config.h"
    #include "fc/fc_core.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"

    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/mixer_profile.h"
    #include "flight/pid.h"

    #include "io/gps.h"
    #include "io/vtx.h"

    #include "navigation/navigation.h"

    #include "programming/global_variables.h"
    #include "programming/logic_condition.h"
    #include "programming/pid.h"

    #include "rx/rx.h"
    #include "rx/msp_override.h"

    #include "sensors/battery.h"
    #include "sensors/diagnostics.h"
    #include "sensors/pitotmeter.h"
    #include "sensors/rangefinder.h"

    PG_REGISTER_ARRAY(mixerProfile_t, MAX_MIXER_PROFILE_COUNT, mixerProfiles, PG_MIXER_PROFILE, 1);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);

    // Inputs of the tests
    int16_t rcCommand[4];
    int16_t axisPID[FLIGHT_DYNAMICS_INDEX_COUNT];
    uint32_t armingFlags;
    uint32_t flightModeFlags;
    uint32_t stateFlags;
    mixerConfig_t currentMixerConfig;
    bool isMixerTransitionMixing;
    static bool testFailsafeActive;
    static bool testEmergencyLanding;
    static bool testThrottleStickLow;
    static bool testReversibleMotors;
    static int16_t testPotChannel;

    bool failsafeIsActive(void) { return testFailsafeActive; }
    bool navigationIsExecutingAnEmergencyLanding(void) { return testEmergencyLanding; }
    bool throttleStickIsLow(void) { return testThrottleStickLow; }
    bool feature(uint32_t mask) { return testReversibleMotors && mask == FEATURE_REVERSIBLE_MOTORS; }
    int16_t rxGetChannelValue(unsigned channelNumber) { return channelNumber == 5 ? testPotChannel : 1500; }

    // Storage and stand-ins that only have to exist
    attitudeEulerAngles_t attitude;
    systemConfig_t systemConfig_System;
    navConfig_t navConfig_System;
    static batteryProfile_t testBatteryProfile;
    const batteryProfile_t *currentBatteryProfile = &testBatteryProfile;
    pidProfile_t pidProfile_Instance;
    pidProfile_t *pidProfile_ProfileCurrent = &pidProfile_Instance;
    gpsSolutionData_t gpsSol;
    navSystemStatus_t NAV_Status;
    int currentMixerProfileIndex;
    bool cliMode;
    uint32_t GPS_distanceToHome;
    uint8_t posControl[4096];   // Private to navigation, never read here
    typedef uint32_t stubNavigationFSMStateFlags_t;

    timeMs_t millis(void) { return 0; }
    void delay(timeMs_t ms) { (void)ms; }
    bool IS_RC_MODE_ACTIVE(boxId_e boxId) { (void)boxId; return false; }
    bool isAmperageConfigured(void) { return false; }
    float calculateThrottleCompensationFactor(void) { return 1.0f; }
    bool navigationRequiresAutoThrottleMode(void) { return false; }
    bool navigationIsFlyingAutonomousMode(void) { return false; }
    bool isFixedwingAutoSpeedActive(void) { return false; }
    mixerProfileAT_t mixerProfileAT;
    int nextMixerProfileIndex;
    bool mixerATIsActive(void) { return false; }
    float mixerATGetPusherScale(void) { return 1.0f; }
    float mixerATGetLiftScale(void) { return 1.0f; }
    float mixerATGetMcAuthorityScale(void) { return 1.0f; }
    float mixerATGetFwAuthorityScale(void) { return 1.0f; }
    float mixerATGetTailSitterMcAuthorityScale(void) { return 1.0f; }
    bool mixerATGetPostSwitchFadeMotorOutput(uint8_t motorIndex, int16_t motorStopOutput,
        int16_t currentOutput, int16_t *output)
    {
        (void)motorIndex; (void)motorStopOutput; (void)currentOutput; (void)output;
        return false;
    }
    int16_t getAutoTransitionTargetStabilizedInput(flight_dynamics_index_t axis) { (void)axis; return 0; }
    int16_t getAutoTransitionTargetAxisPID(flight_dynamics_index_t axis) { (void)axis; return 0; }
    void gvSet(uint8_t index, int32_t value) { (void)index; (void)value; }
    int32_t gvGet(uint8_t index) { (void)index; return 0; }
    void updateHeadingHoldTarget(int16_t heading) { (void)heading; }
    uint8_t getConfigProfile(void) { return 0; }
    bool setConfigProfile(uint8_t profileIndex) { (void)profileIndex; return false; }
    void pidInit(void) {}
    bool pidInitFilters(void) { return false; }
    void schedulePidGainsUpdate(void) {}
    void navigationUsePIDs(void) {}
    stubNavigationFSMStateFlags_t navGetCurrentStateFlags(void) { return 0; }
    bool geoConvertGeodeticToLocal(fpVector3_t *pos, const gpsOrigin_t *origin,
        const gpsLocation_t *llh, geoAltitudeConversionMode_e altConv)
    {
        (void)pos; (void)origin; (void)llh; (void)altConv;
        return false;
    }
    uint32_t calculateDistanceToDestination(const fpVector3_t *destinationPos) { (void)destinationPos; return 0; }
    float getFlightTime(void) { return 0.0f; }
    uint32_t getTotalTravelDistance(void) { return 0; }
    uint16_t getRSSI(void) { return 0; }
    uint16_t getBatteryVoltage(void) { return 0; }
    uint16_t getBatteryAverageCellVoltage(void) { return 0; }
    uint8_t getBatteryCellCount(void) { return 0; }
    int16_t getAmperage(void) { return 0; }
    int32_t getMAhDrawn(void) { return 0; }
    hardwareSensorStatus_e getHwGPSStatus(void) { return HW_SENSOR_NONE; }
    float getEstimatedActualPosition(int axis) { (void)axis; return 0.0f; }
    float getEstimatedActualVelocity(int axis) { (void)axis; return 0.0f; }
    uint8_t getConfigBatteryProfile(void) { return 0; }
    uint16_t getFlownLoiterRadius(void) { return 0; }
    bool isEstimatedAglTrusted(void) { return false; }
    float getEstimatedAglPosition(void) { return 0.0f; }
    int32_t rangefinderGetLatestRawAltitude(void) { return 0; }
    int32_t programmingPidGetOutput(uint8_t i) { (void)i; return 0; }
    failsafePhase_e failsafePhase(void) { return FAILSAFE_IDLE; }
    vtxSettingsConfig_t vtxSettingsConfig_System;
    vtxDevice_t *vtxCommonDevice(void) { return NULL; }
    bool vtxCommonGetDeviceCapability(vtxDevice_t *vtxDevice, vtxDeviceCapability_t *pDeviceCapability)
    {
        (void)vtxDevice; (void)pDeviceCapability;
        return false;
    }
    void vtxCommonSetPowerByIndex(vtxDevice_t *vtxDevice, uint8_t index) { (void)vtxDevice; (void)index; }
    void vtxCommonSetBandAndChannel(vtxDevice_t *vtxDevice, uint8_t band, uint8_t channel)
    {
        (void)vtxDevice; (void)band; (void)channel;
    }
    void setGimbalSensitivity(int16_t sensitivity) { (void)sensitivity; }
    void ioPortExpanderSet(uint8_t pin, uint8_t value) { (void)pin; (void)value; }
    void ioPortExpanderSync(void) {}
    bool navigationSetAltitudeTargetWithDatum(geoAltitudeDatumFlag_e datumFlag, int32_t targetAltitudeCm)
    {
        (void)datumFlag; (void)targetAltitudeCm;
        return false;
    }
    bool activateRTHMode(void) { return false; }
    bool activateForcedLanding(void) { return false; }
    bool navGetMissionWaypointByRelativeIndex(int16_t relativeIndex, navWaypoint_t *wpData)
    {
        (void)relativeIndex; (void)wpData; return false;
    }
    geoAltitudeConversionMode_e waypointMissionAltConvMode(geoAltitudeDatumFlag_e datumFlag)
    {
        (void)datumFlag; return GEO_ALT_ABSOLUTE;
    }
    float getAirspeedEstimate(void) { return 0.0f; }
    bool isEstimatedWindSpeedValid(void) { return false; }
    float getEstimatedHorizontalWindSpeed(uint16_t *angle) { (void)angle; return 0.0f; }
    rxLinkStatistics_t rxLinkStatistics;
    bool mspOverrideFlightAxisAngleActive(uint8_t axis, int *target) { (void)axis; (void)target; return false; }
    bool mspOverrideFlightAxisRateActive(uint8_t axis, int *target) { (void)axis; (void)target; return false; }
}

#include "gtest/gtest.h"

namespace {

constexpr float DT = 0.002f;    // 500Hz
constexpr int SLEW_STEPS = 300; // 0.6s, more than the 0.5s a full sweep takes

class DiffThrustTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(axisPID, 0, sizeof(axisPID));
        memset(&currentMixerConfig, 0, sizeof(currentMixerConfig));
        memset(&testBatteryProfile, 0, sizeof(testBatteryProfile));
        memset(logicConditionsMutable(0), 0, sizeof(logicCondition_t) * MAX_LOGIC_CONDITIONS);
        logicConditionReset();
        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = ARMED;
        isMixerTransitionMixing = false;
        testFailsafeActive = false;
        testEmergencyLanding = false;
        testThrottleStickLow = false;
        testReversibleMotors = false;
        testPotChannel = 1500;

        testBatteryProfile.motor.throttleIdle = 15.0f;
        testBatteryProfile.motor.throttleScale = 1.0f;
        motorConfigMutable()->mincommand = 1000;
        reversibleMotorsConfigMutable()->deadband_low = 1406;
        reversibleMotorsConfigMutable()->deadband_high = 1514;
        reversibleMotorsConfigMutable()->neutral = 1460;
        rcControlsConfigMutable()->mid_throttle_deadband = 50;

        setMotors(0.3f, 0.15f);
        setPlatform(PLATFORM_AIRPLANE);
        mixerInit();

        // The slew state is static in mixer.c, a cycle as multirotor clears it
        logicConditionUpdateTask(0);
        setPlatform(PLATFORM_MULTIROTOR);
        mixTable(DT);
        setPlatform(PLATFORM_AIRPLANE);

        rcCommand[THROTTLE] = 1575;
        axisPID[YAW] = 500;
    }

    void setMotor(int index, float throttle, float yaw)
    {
        motorMixer_t *mixer = primaryMotorMixerMutable(index);
        mixer->throttle = throttle;
        mixer->roll = 0.0f;
        mixer->pitch = 0.0f;
        mixer->yaw = yaw;
    }

    // Same steps as a mixer profile switch: new weights in the active mixer, state kept
    void setMotors(float outerYaw, float innerYaw)
    {
        setMotor(0, 1.0f, outerYaw);
        setMotor(1, 1.0f, -outerYaw);
        setMotor(2, 1.0f, innerYaw);
        setMotor(3, 1.0f, -innerYaw);
        loadPrimaryMotorMixer();
    }

    void setPlatform(flyingPlatformType_e platformType)
    {
        currentMixerConfig.platformType = platformType;
        mixerUpdateStateFlags();
    }

    void setLogicCondition(int index, bool enabled, int operation, int value)
    {
        logicCondition_t *condition = logicConditionsMutable(index);
        condition->enabled = enabled;
        condition->activatorId = -1;
        condition->operation = static_cast<logicOperation_e>(operation);
        condition->operandA.type = LOGIC_CONDITION_OPERAND_TYPE_VALUE;
        condition->operandA.value = value;
        logicConditionUpdateTask(0);
    }

    void setOverride(bool enabled, int percent)
    {
        setLogicCondition(0, enabled, LOGIC_CONDITION_OVERRIDE_DIFF_THRUST, percent);
    }

    void run(int steps, float dT = DT)
    {
        for (int i = 0; i < steps; i++) {
            mixTable(dT);
        }
    }

    void setThrottlePercent(float percent)
    {
        rcCommand[THROTTLE] = lrintf(1150 + 8.5f * percent);
    }

    // In percent of the throttle range above idle, 2us for the conversions to int
    void expectPercent(float m0, float m1, float m2, float m3)
    {
        const float expected[] = { m0, m1, m2, m3 };
        for (int i = 0; i < 4; i++) {
            EXPECT_NEAR(1150 + 8.5f * expected[i], motor[i], 2)
                << "motor " << i << ", throttle " << rcCommand[THROTTLE];
        }
    }

    // Largest change of any motor within one cycle. In failsafe the motor mixer may also
    // go below idle, that change of the limit is not part of the slew.
    int runAndGetLargestStep(int steps)
    {
        int largestStep = 0;
        for (int step = 0; step < steps; step++) {
            int16_t before[4];
            memcpy(before, motor, sizeof(before));
            mixTable(DT);
            for (int i = 0; i < 4; i++) {
                largestStep = MAX(largestStep, abs(MAX(motor[i], 1150) - MAX(before[i], 1150)));
            }
        }
        return largestStep;
    }
};

TEST_F(DiffThrustTest, ConfiguredWeightsWithoutOverride)
{
    run(1);
    EXPECT_EQ(1425, motor[0]);
    EXPECT_EQ(1725, motor[1]);
    EXPECT_EQ(1500, motor[2]);
    EXPECT_EQ(1650, motor[3]);
}

TEST_F(DiffThrustTest, OperationReturnsTrueAlsoForZero)
{
    setOverride(true, 0);
    EXPECT_EQ(1, logicConditionGetValue(0));
}

TEST_F(DiffThrustTest, FullYawOverThrottle)
{
    const struct { float throttle, inner, outer, halfInner, halfOuter; } rows[] = {
        { 100, 50, 100, 75,   100  },
        { 90,  50, 100, 70,   95   },
        { 75,  50, 100, 62.5, 87.5 },
        { 50,  25, 75,  37.5, 62.5 },
        { 45,  20, 70,  32.5, 57.5 },
        { 25,  20, 70,  22.5, 47.5 },
        { 20,  20, 70,  20,   45   },
        { 10,  10, 35,  10,   22.5 },
        { 0,   0,  0,   0,    0    },
    };

    setOverride(true, 100);
    run(SLEW_STEPS);
    for (const auto &row : rows) {
        setThrottlePercent(row.throttle);
        axisPID[YAW] = 500;
        run(1);
        expectPercent(row.inner, row.outer, row.halfInner, row.halfOuter);
        axisPID[YAW] = -500;
        run(1);
        expectPercent(row.outer, row.inner, row.halfOuter, row.halfInner);
    }
}

TEST_F(DiffThrustTest, InvertedMotorDirectionSwapsTheSides)
{
    currentMixerConfig.motorDirectionInverted = true;
    mixerInit();
    run(1);
    ASSERT_EQ(1725, motor[0]);

    setOverride(true, 100);
    run(SLEW_STEPS);
    expectPercent(75, 25, 62.5, 37.5);
}

TEST_F(DiffThrustTest, DifferenceFollowsPercentageAndYaw)
{
    setOverride(true, 50);
    run(SLEW_STEPS);
    expectPercent(37.5, 62.5, 43.75, 56.25);

    setThrottlePercent(100);
    run(1);
    expectPercent(75, 100, 87.5, 100);

    setThrottlePercent(25);
    run(1);
    expectPercent(20, 45, 22.5, 35);

    setThrottlePercent(50);
    setOverride(true, 100);
    axisPID[YAW] = 250;
    run(SLEW_STEPS);
    expectPercent(37.5, 62.5, 43.75, 56.25);

    axisPID[YAW] = 900;     // Not more than full yaw
    run(1);
    expectPercent(25, 75, 37.5, 62.5);
}

TEST_F(DiffThrustTest, ZeroPercentKeepsAllMotorsAtTheThrottle)
{
    setOverride(true, 0);
    run(SLEW_STEPS);
    for (int throttle = 0; throttle <= 100; throttle += 10) {
        setThrottlePercent(throttle);
        run(1);
        expectPercent(throttle, throttle, throttle, throttle);
    }
}

TEST_F(DiffThrustTest, OperandIsConstrained)
{
    setOverride(true, 250);
    run(SLEW_STEPS);
    expectPercent(25, 75, 37.5, 62.5);

    setOverride(true, -20);
    run(SLEW_STEPS);
    expectPercent(50, 50, 50, 50);
}

TEST_F(DiffThrustTest, PotOnRcChannel)
{
    // LC0 = CH6 - 1000, LC1 = LC0 / 10, LC2 = override with LC1
    logicCondition_t *conditions = logicConditionsMutable(0);
    conditions[0] = {
        { 6, LOGIC_CONDITION_OPERAND_TYPE_RC_CHANNEL }, { 1000, LOGIC_CONDITION_OPERAND_TYPE_VALUE },
        1, -1, LOGIC_CONDITION_SUB, 0
    };
    conditions[1] = {
        { 0, LOGIC_CONDITION_OPERAND_TYPE_LC }, { 10, LOGIC_CONDITION_OPERAND_TYPE_VALUE },
        1, -1, LOGIC_CONDITION_DIV, 0
    };
    conditions[2] = {
        { 1, LOGIC_CONDITION_OPERAND_TYPE_LC }, { 0, LOGIC_CONDITION_OPERAND_TYPE_VALUE },
        1, -1, LOGIC_CONDITION_OVERRIDE_DIFF_THRUST, 0
    };

    testPotChannel = 1500;
    logicConditionUpdateTask(0);
    run(SLEW_STEPS);
    expectPercent(37.5, 62.5, 43.75, 56.25);

    testPotChannel = 988;
    logicConditionUpdateTask(0);
    run(SLEW_STEPS);
    expectPercent(50, 50, 50, 50);
}

TEST_F(DiffThrustTest, WorksInManualMode)
{
    flightModeFlags = MANUAL_MODE;
    axisPID[YAW] = 0;
    rcCommand[YAW] = 500;
    setOverride(true, 100);
    run(SLEW_STEPS);
    expectPercent(25, 75, 37.5, 62.5);
}

TEST_F(DiffThrustTest, MotorWithoutYawWeightStaysAtTheThrottle)
{
    setMotors(0.3f, 0.0f);
    setOverride(true, 100);
    run(SLEW_STEPS);
    for (const float throttle : { 0.0f, 25.0f, 100.0f }) {
        setThrottlePercent(throttle);
        run(1);
        EXPECT_NEAR(rcCommand[THROTTLE], motor[2], 1);
        EXPECT_NEAR(rcCommand[THROTTLE], motor[3], 1);
    }
}

TEST_F(DiffThrustTest, LargestWeightMayBeNegative)
{
    setMotor(0, 1.0f, 0.15f);
    loadPrimaryMotorMixer();
    setOverride(true, 100);
    run(SLEW_STEPS);
    expectPercent(37.5, 75, 37.5, 62.5);
}

TEST_F(DiffThrustTest, StoppedMotorDoesNotCount)
{
    setMotor(2, 0.0f, 0.9f);
    loadPrimaryMotorMixer();
    setOverride(true, 100);
    run(SLEW_STEPS);
    EXPECT_NEAR(1362, motor[0], 2);
    EXPECT_NEAR(1787, motor[1], 2);
    EXPECT_EQ(1000, motor[2]);
}

TEST_F(DiffThrustTest, RuleUsesTheThrottleOfEachMotor)
{
    // 1800 * 0.9 = 1620, that is 55.3% for motor 0 and 76.5% for motor 1
    setMotor(0, 0.9f, 0.3f);
    loadPrimaryMotorMixer();
    rcCommand[THROTTLE] = 1800;
    setOverride(true, 100);
    run(SLEW_STEPS);
    EXPECT_NEAR(1407, motor[0], 2);     // 30.3%
    EXPECT_NEAR(2000, motor[1], 2);
}

TEST_F(DiffThrustTest, NoMotorLeavesFloorAndRange)
{
    std::mt19937 rng(1);
    auto pick = [&rng](int low, int high) { return std::uniform_int_distribution<int>(low, high)(rng); };

    for (int n = 0; n < 300; n++) {
        for (int i = 0; i < 4; i++) {
            setMotor(i, 1.0f, pick(-100, 100) / 100.0f);
        }
        loadPrimaryMotorMixer();
        setOverride(true, pick(0, 100));
        run(SLEW_STEPS);
        for (int k = 0; k < 50; k++) {
            rcCommand[THROTTLE] = pick(1000, 2000);
            axisPID[YAW] = pick(-600, 600);
            run(1);
            const int lowest = constrain(rcCommand[THROTTLE], 1150, 1320);  // 1320 = 20%
            for (int i = 0; i < 4; i++) {
                ASSERT_GE(motor[i], lowest - 1);
                ASSERT_LE(motor[i], 2000);
                if (rcCommand[THROTTLE] <= 1150) {
                    ASSERT_EQ(1150, motor[i]);
                }
            }
        }
    }
}

TEST_F(DiffThrustTest, RollAndPitchStayOnTheMotors)
{
    setMotors(0.0f, 0.0f);
    primaryMotorMixerMutable(0)->pitch = -0.2f;
    primaryMotorMixerMutable(1)->pitch = 0.2f;
    primaryMotorMixerMutable(2)->roll = 0.1f;
    loadPrimaryMotorMixer();
    axisPID[PITCH] = 100;
    axisPID[ROLL] = 100;
    setOverride(true, 100);
    run(SLEW_STEPS);
    EXPECT_EQ(1555, motor[0]);
    EXPECT_EQ(1595, motor[1]);
    EXPECT_EQ(1585, motor[2]);

    // Together with yaw both add up
    primaryMotorMixerMutable(0)->yaw = 0.3f;
    primaryMotorMixerMutable(1)->yaw = -0.3f;
    loadPrimaryMotorMixer();
    run(SLEW_STEPS);
    EXPECT_NEAR(1342, motor[0], 2);     // 25% - 20us
    EXPECT_NEAR(1807, motor[1], 2);     // 75% + 20us
    EXPECT_NEAR(1585, motor[2], 1);
}

TEST_F(DiffThrustTest, YawDoesNotSlowDownAMotorThatPitchHasBelowTheFloor)
{
    // Throttle 30%, pitch takes 170us = 20% from motor 0 and gives it to motor 1
    setMotors(0.3f, 0.0f);
    primaryMotorMixerMutable(0)->pitch = -0.34f;
    primaryMotorMixerMutable(1)->pitch = 0.34f;
    loadPrimaryMotorMixer();
    axisPID[PITCH] = 500;
    setThrottlePercent(30);
    setOverride(true, 100);
    run(SLEW_STEPS);
    expectPercent(10, 90, 30, 30);
}

TEST_F(DiffThrustTest, ThrottleOverrideBatteryScalingAndRateLimitCountFirst)
{
    setOverride(true, 100);
    run(SLEW_STEPS);

    testBatteryProfile.motor.throttleScale = 0.5f;
    run(1);
    expectPercent(20, 70, 22.5, 47.5);      // Stick at 50%, throttle 25%
    testBatteryProfile.motor.throttleScale = 1.0f;

    testBatteryProfile.motor.throttleRateLimiter = 1000;    // ms for 1000us
    mixerUpdateThrottleRateLimit();
    setThrottlePercent(0);
    run(500);
    setThrottlePercent(100);
    run(85);                                // 170us of 850us, 20%
    expectPercent(20, 70, 20, 45);
    testBatteryProfile.motor.throttleRateLimiter = 0;
    mixerUpdateThrottleRateLimit();

    setLogicCondition(1, true, LOGIC_CONDITION_OVERRIDE_THROTTLE, 1575);
    run(1);
    expectPercent(25, 75, 37.5, 62.5);
}

TEST_F(DiffThrustTest, EmergencyLandingKeepsYawOffTheMotors)
{
    setOverride(true, 100);
    run(SLEW_STEPS);
    testEmergencyLanding = true;
    for (const bool failsafe : { false, true }) {
        testFailsafeActive = failsafe;
        run(1);
        for (int i = 0; i < 4; i++) {
            EXPECT_EQ(1575, motor[i]);
        }
    }
}

TEST_F(DiffThrustTest, OperandStepIsSlewed)
{
    setOverride(true, 0);
    run(SLEW_STEPS);

    setOverride(true, 100);
    run(125);
    expectPercent(37.5, 62.5, 43.75, 56.25);    // 50% after 0.25s
    run(126);
    expectPercent(25, 75, 37.5, 62.5);

    setOverride(true, 0);
    run(125);
    expectPercent(37.5, 62.5, 43.75, 56.25);
    run(126);
    expectPercent(50, 50, 50, 50);
}

TEST_F(DiffThrustTest, SlewDependsOnTimeNotOnCycles)
{
    setOverride(true, 0);
    run(SLEW_STEPS);
    setOverride(true, 100);
    run(25, 0.01f);
    expectPercent(37.5, 62.5, 43.75, 56.25);
}

TEST_F(DiffThrustTest, SwitchingOnAndOffBlends)
{
    run(1);
    ASSERT_EQ(1425, motor[0]);

    // Halfway: half of the configured 150us and half of the 212us of the rule
    setOverride(true, 100);
    run(125);
    EXPECT_NEAR(1394, motor[0], 2);
    EXPECT_NEAR(1756, motor[1], 2);
    run(126);
    expectPercent(25, 75, 37.5, 62.5);

    // A value that changes while the operation is off has no effect any more
    setOverride(false, 0);
    run(125);
    EXPECT_NEAR(1394, motor[0], 2);
    EXPECT_NEAR(1756, motor[1], 2);
    run(126);
    EXPECT_EQ(1425, motor[0]);
    EXPECT_EQ(1725, motor[1]);
    EXPECT_EQ(1500, motor[2]);
    EXPECT_EQ(1650, motor[3]);

    // Really released: other weights count in the first cycle
    setMotors(0.1f, 0.05f);
    run(1);
    EXPECT_EQ(1525, motor[0]);
    EXPECT_EQ(1625, motor[1]);
}

TEST_F(DiffThrustTest, StartsWithTheNewValueAfterItWasOff)
{
    setOverride(true, 100);
    run(SLEW_STEPS);
    setOverride(false, 0);
    run(SLEW_STEPS);

    // Halfway: half of the configured 150us, nothing left of the 100 percent
    setOverride(true, 0);
    run(125);
    EXPECT_NEAR(1500, motor[0], 2);
    EXPECT_NEAR(1650, motor[1], 2);
}

// A weight of 1.0 slewed with 2.0 per second changes a motor by up to 2000us/s at full
// yaw, that is 4us per cycle, plus 2us for the conversions to int
TEST_F(DiffThrustTest, NoStepWhateverIsSwitched)
{
    std::mt19937 rng(2);
    auto pick = [&rng](int low, int high) { return std::uniform_int_distribution<int>(low, high)(rng); };

    for (int n = 0; n < 200; n++) {
        testFailsafeActive = false;
        isMixerTransitionMixing = false;
        currentMixerConfig.transition_PID_mmix_multiplier_yaw = 1000;
        setMotors(pick(-100, 100) / 100.0f, pick(-100, 100) / 100.0f);
        rcCommand[THROTTLE] = pick(1000, 2000);
        axisPID[YAW] = pick(-500, 500);
        setOverride(pick(0, 1), pick(0, 100));
        run(SLEW_STEPS);
        for (int k = 0; k < 10; k++) {
            setOverride(pick(0, 1), pick(0, 100));
            testFailsafeActive = pick(0, 3) == 0;
            isMixerTransitionMixing = pick(0, 3) == 0;
            ASSERT_LE(runAndGetLargestStep(pick(1, SLEW_STEPS)), 6);
        }
    }
}

TEST_F(DiffThrustTest, FailsafeUsesTheConfiguredWeight)
{
    setOverride(true, 100);
    run(SLEW_STEPS);

    // Weight 0.3 is 30%, a difference of 15%
    testFailsafeActive = true;
    run(1);
    expectPercent(25.1f, 74.9f, 37.55f, 62.45f);
    run(175);
    expectPercent(42.5, 57.5, 46.25, 53.75);

    // The pot has no say as long as failsafe is active
    setOverride(true, 0);
    run(SLEW_STEPS);
    expectPercent(42.5, 57.5, 46.25, 53.75);

    // Back to 100% within 0.35s, 80% after 0.25s
    setOverride(true, 100);
    testFailsafeActive = false;
    run(125);
    expectPercent(30, 70, 40, 60);
    run(51);
    expectPercent(25, 75, 37.5, 62.5);
}

TEST_F(DiffThrustTest, FailsafeWithAWeightAboveOne)
{
    setMotors(1.5f, 0.75f);
    setOverride(true, 0);
    run(SLEW_STEPS);
    testFailsafeActive = true;
    run(SLEW_STEPS);
    expectPercent(25, 75, 37.5, 62.5);
}

TEST_F(DiffThrustTest, FailsafeWithThrottleBelowIdle)
{
    setOverride(true, 100);
    run(SLEW_STEPS);
    testFailsafeActive = true;
    rcCommand[THROTTLE] = 1000;
    run(1);
    expectPercent(0, 0, 0, 0);
}

TEST_F(DiffThrustTest, MixerTransitionBlendsToTheConfiguredWeights)
{
    currentMixerConfig.transition_PID_mmix_multiplier_yaw = 1000;
    setOverride(true, 0);
    run(SLEW_STEPS);
    expectPercent(50, 50, 50, 50);

    isMixerTransitionMixing = true;
    run(1);
    expectPercent(50, 50, 50, 50);
    run(SLEW_STEPS);
    EXPECT_EQ(1425, motor[0]);
    EXPECT_EQ(1725, motor[1]);
}

TEST_F(DiffThrustTest, OtherPlatformsGetTheConfiguredWeightsAtOnce)
{
    setOverride(true, 0);
    for (const flyingPlatformType_e platform : { PLATFORM_MULTIROTOR, PLATFORM_TRICOPTER, PLATFORM_ROVER, PLATFORM_BOAT }) {
        setPlatform(PLATFORM_AIRPLANE);
        run(SLEW_STEPS);
        expectPercent(50, 50, 50, 50);

        setPlatform(platform);
        run(1);
        EXPECT_EQ(1425, motor[0]) << platform;
        EXPECT_EQ(1725, motor[1]) << platform;
    }
}

TEST_F(DiffThrustTest, SecondAirplaneMixerProfile)
{
    // The largest weight follows the rule, whatever the profile has configured
    setOverride(true, 100);
    run(SLEW_STEPS);
    setMotors(0.6f, 0.6f);
    run(1);
    expectPercent(25, 75, 25, 75);
}

TEST_F(DiffThrustTest, StartsWithTheValueSetWhileTheMotorsWereStopped)
{
    setOverride(true, 100);
    run(SLEW_STEPS);
    testThrottleStickLow = true;
    setOverride(true, 0);
    run(SLEW_STEPS);
    EXPECT_EQ(1150, motor[0]);
    EXPECT_EQ(1150, motor[1]);

    testThrottleStickLow = false;
    run(1);
    expectPercent(50, 50, 50, 50);

    armingFlags = 0;
    setOverride(true, 100);
    run(SLEW_STEPS);
    EXPECT_EQ(1000, motor[0]);
    EXPECT_EQ(1000, motor[1]);

    armingFlags = ARMED;
    run(1);
    expectPercent(25, 75, 37.5, 62.5);
}

TEST_F(DiffThrustTest, MotorStopWinsOverTheRule)
{
    currentMixerConfig.motorstopOnLow = true;
    mixerInit();
    setOverride(true, 100);
    run(SLEW_STEPS);
    testThrottleStickLow = true;
    run(1);
    for (int i = 0; i < 4; i++) {
        EXPECT_EQ(1000, motor[i]);
    }
}

TEST_F(DiffThrustTest, LargestWeightOnTheLastMotors)
{
    setMotors(0.15f, 0.3f);
    setOverride(true, 100);
    run(SLEW_STEPS);
    expectPercent(37.5, 62.5, 25, 75);
}

TEST_F(DiffThrustTest, MotorForMixerTransitionDoesNotCount)
{
    setMotor(3, -1.2f, 0.9f);
    loadPrimaryMotorMixer();
    setOverride(true, 100);
    run(SLEW_STEPS);
    EXPECT_NEAR(1362, motor[0], 2);
    EXPECT_NEAR(1787, motor[1], 2);
    EXPECT_NEAR(1469, motor[2], 2);
    EXPECT_EQ(1000, motor[3]);
}

TEST_F(DiffThrustTest, StoppedMotorCausesNoStep)
{
    setMotor(2, 0.0f, 1.0f);
    loadPrimaryMotorMixer();
    setThrottlePercent(10);
    run(1);
    setOverride(true, 100);
    EXPECT_LE(runAndGetLargestStep(SLEW_STEPS), 6);
    setOverride(false, 0);
    EXPECT_LE(runAndGetLargestStep(SLEW_STEPS), 6);
}

TEST_F(DiffThrustTest, StartsOverAfterAMixerWithoutYawWeights)
{
    setOverride(true, 100);
    run(SLEW_STEPS);
    setMotors(0.0f, 0.0f);
    run(1);
    EXPECT_EQ(1575, motor[0]);

    setMotors(0.3f, 0.15f);
    run(1);
    EXPECT_NEAR(1425, motor[0], 2);
    EXPECT_NEAR(1725, motor[1], 2);
}

TEST_F(DiffThrustTest, ThrottleBelowIdleAfterAMotorStop)
{
    // The rate limit starts at mincommand and needs 150ms to idle
    currentMixerConfig.motorstopOnLow = true;
    mixerInit();
    testBatteryProfile.motor.throttleRateLimiter = 1000;
    mixerUpdateThrottleRateLimit();
    setOverride(true, 100);
    testThrottleStickLow = true;
    run(SLEW_STEPS);
    ASSERT_EQ(1000, motor[0]);

    testThrottleStickLow = false;
    for (int i = 0; i < 74; i++) {
        run(1);
        ASSERT_LT(mixerThrottleCommand, 1150);
        expectPercent(0, 0, 0, 0);
    }
    for (int i = 0; i < 200; i++) {
        run(1);
        ASSERT_LE(motor[0], motor[1]);
    }
}

TEST_F(DiffThrustTest, FailsafeAtLowThrottleKeepsAllMotorsAtIdle)
{
    setMotors(0.6f, 0.3f);
    for (const int throttle : { 1000, 1150, 1200, 1300 }) {
        rcCommand[THROTTLE] = throttle;
        testFailsafeActive = false;
        setOverride(false, 0);
        run(SLEW_STEPS);

        // Failsafe while the operation still blends in, and while it blends out
        setOverride(true, 100);
        run(20);
        testFailsafeActive = true;
        for (const bool enabled : { true, false }) {
            setOverride(enabled, 100);
            for (int step = 0; step < 245; step++) {
                run(1);
                for (int i = 0; i < 4; i++) {
                    ASSERT_GE(motor[i], 1150) << "motor " << i << ", throttle " << throttle << ", step " << step;
                }
            }
        }
    }
}

// Last test: mixerInit() halves the static mixerScale and never sets it back
TEST_F(DiffThrustTest, ReversibleMotorsFollowTheRuleOnlyForward)
{
    testReversibleMotors = true;
    mixerInit();

    // Forward range 1550 to 2000. Configured weights: 0.3 * 500 * 0.5 = 75us
    rcCommand[THROTTLE] = 1775;
    run(1);
    EXPECT_EQ(1700, motor[0]);
    EXPECT_EQ(1850, motor[1]);

    setOverride(true, 100);
    run(SLEW_STEPS);
    EXPECT_NEAR(1662, motor[0], 2);     // 25%
    EXPECT_NEAR(1887, motor[1], 2);     // 75%
    rcCommand[THROTTLE] = 1500;         // In the deadband
    run(1);
    EXPECT_EQ(1550, motor[0]);
    EXPECT_EQ(1550, motor[1]);

    // Backward range 1000 to 1450, blends to the configured weights
    rcCommand[THROTTLE] = 1225;
    run(1);
    EXPECT_NEAR(1225, motor[0], 1);
    EXPECT_NEAR(1225, motor[1], 1);
    EXPECT_LE(runAndGetLargestStep(SLEW_STEPS), 6);
    EXPECT_EQ(1150, motor[0]);
    EXPECT_EQ(1300, motor[1]);

    // Forward again, starts from the configured weights
    rcCommand[THROTTLE] = 1775;
    run(1);
    EXPECT_NEAR(1700, motor[0], 2);
    run(SLEW_STEPS);
    EXPECT_NEAR(1662, motor[0], 2);
}

} // namespace
