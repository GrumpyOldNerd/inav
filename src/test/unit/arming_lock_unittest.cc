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

// Arming lock while the Configurator is connected (MSP2_INAV_SET_ARMING_DISABLED).
// Runs the real tryArm(), disarm() and updateArmingStatus() of fc/fc_core.c.

#include "gtest/gtest.h"

extern "C" {
    #include "platform.h"

    #include "common/time.h"
    #include "config/parameter_group.h"
    #include "drivers/pwm_output.h"
    #include "fc/config.h"
    #include "fc/fc_core.h"
    #include "fc/multifunction.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "io/beeper.h"
    #include "navigation/navigation.h"
    #include "programming/logic_condition.h"

    void testUpdateArmingStatus(void);

    static uint32_t nowMs;
    static bool armSwitch, turtleSwitch, throttleLow, stillFlying;

    armingConfig_t armingConfig_System;
    failsafeConfig_t failsafeConfig_System;
    attitudeEulerAngles_t attitude;
    uint16_t averageSystemLoadPercent;
    uint64_t logicConditionsGlobalFlags;
    uint8_t multiFunctionFlags;

    timeMs_t millis(void) { return nowMs; }
    timeUs_t micros(void) { return (timeUs_t)nowMs * 1000; }
    bool IS_RC_MODE_ACTIVE(boxId_e boxId) { return (boxId == BOXARM && armSwitch) || (boxId == BOXTURTLE && turtleSwitch); }
    bool throttleStickIsLow(void) { return throttleLow; }
    bool isProbablyStillFlying(void) { return stillFlying; }

    // A board with nothing to complain about
    bool accIsCalibrationComplete(void) { return true; }
    bool baroIsCalibrationComplete(void) { return true; }
    bool compassIsCalibrationComplete(void) { return true; }
    bool gyroIsCalibrationComplete(void) { return true; }
    bool pitotIsCalibrationComplete(void) { return true; }
    bool navIsCalibrationComplete(void) { return true; }
    bool failsafeIsReceivingRxData(void) { return true; }
    bool isHardwareHealthy(void) { return true; }
    bool isModeActivationConditionPresent(boxId_e) { return false; }
    bool isMotorProtocolDshot(void) { return true; }
    bool isNavLaunchEnabled(void) { return false; }
    bool isRollPitchStickDeflected(uint8_t) { return false; }
    bool navigationPositionEstimateIsHealthy(void) { return true; }
    navArmingBlocker_e navigationIsBlockingArming(bool *) { return NAV_ARMING_BLOCKER_NONE; }
    float getEstimatedActualVelocity(int) { return 0; }
    timeUs_t getLastDshotBeeperCommandTimeUs(void) { return 0; }
    timeUs_t getDShotBeaconGuardDelayUs(void) { return 0; }

    void beeper(beeperMode_e) {}
    void beeperConfirmationBeeps(uint8_t) {}
    void logicConditionReset(void) {}
    void motorWizardStop(void) {}
    void navigationVtolMcProtectionResetTransientStates(void) {}
    void programmingPidReset(void) {}
    void resetHeadingHoldTarget(int16_t) {}
    void resetLandingDetectorActiveState(void) {}
    void sendDShotCommand(dshotCommands_e) {}
    void statsOnArm(void) {}
    void statsOnDisarm(void) {}
    void warningLedDisable(void) {}
    void warningLedFlash(void) {}
    void warningLedUpdate(void) {}
}

class ArmingLockTest : public ::testing::Test {
protected:
    void SetUp() override {
        armingFlags = 0;
        nowMs += 100000;
        for (int i = 0; i < 20; i++) {
            emergencyArmingUpdate(false, false);    // forget the switch flips of the test before
        }
        armSwitch = turtleSwitch = stillFlying = false;
        throttleLow = true;
        armingConfig_System = {};
        logicConditionsGlobalFlags = 0;
        flightModeFlags = 0;
        stateFlags = SMALL_ANGLE | MULTIROTOR;
        fcSetConfiguratorLock(false);
    }

    // One step of the main loop with the switch where it is, as in processRcStickPositions()
    static bool step() {
        nowMs += 20;
        testUpdateArmingStatus();
        if (armSwitch) {
            tryArm();
        } else {
            emergencyArmingUpdate(false, false);
        }
        return ARMING_FLAG(ARMED);
    }

    static bool setSwitch(bool on) {
        armSwitch = on;
        return step();
    }

    static bool flipSwitch(int times) {
        for (int i = 0; i < times; i++) {
            setSwitch(false);
            setSwitch(true);
        }
        return ARMING_FLAG(ARMED);
    }

    static void overrideArmingSafety() {
        logicConditionsGlobalFlags = LOGIC_CONDITION_GLOBAL_FLAG_OVERRIDE_ARMING_SAFETY;
    }

    static bool locked() {
        return armingFlags & 0x80000000u;
    }
};

TEST_F(ArmingLockTest, ArmsWithoutLock)
{
    EXPECT_FALSE(setSwitch(false));
    EXPECT_TRUE(setSwitch(true));
}

TEST_F(ArmingLockTest, LockNamesItself)
{
    fcSetConfiguratorLock(true);
    step();

    EXPECT_TRUE(locked());
    EXPECT_TRUE(isArmingDisabled());
    EXPECT_EQ(ARMING_DISABLED_CONFIGURATOR, isArmingDisabledReason());
    EXPECT_STREQ("CONFIGURATOR", armingDisableFlagNames[31 - 6]);
}

TEST_F(ArmingLockTest, BlocksArmSwitchAndMsp)
{
    fcSetConfiguratorLock(true);

    EXPECT_FALSE(setSwitch(true));
    setSwitch(false);
    EXPECT_FALSE(fcSetArmState(true));
    EXPECT_FALSE(ARMING_FLAG(ARMED));
}

TEST_F(ArmingLockTest, BlocksEmergencyArming)
{
    fcSetConfiguratorLock(true);
    EXPECT_FALSE(flipSwitch(12));

    // the "emergency ARM" multi function
    emergencyArmingUpdate(true, true);
    EXPECT_FALSE(step());
}

TEST_F(ArmingLockTest, BlocksTurtle)
{
    turtleSwitch = true;
    fcSetConfiguratorLock(true);
    EXPECT_FALSE(setSwitch(true));

    // still on when the lock is released
    fcSetConfiguratorLock(false);
    EXPECT_FALSE(step());

    setSwitch(false);
    EXPECT_TRUE(setSwitch(true));
    EXPECT_TRUE(FLIGHT_MODE(TURTLE_MODE));
}

TEST_F(ArmingLockTest, BlocksLogicConditionOverride)
{
    overrideArmingSafety();
    fcSetConfiguratorLock(true);
    EXPECT_FALSE(setSwitch(true));

    // still on when the lock is released
    fcSetConfiguratorLock(false);
    EXPECT_FALSE(step());
    EXPECT_TRUE(locked());

    setSwitch(false);
    EXPECT_FALSE(locked());
    EXPECT_TRUE(setSwitch(true));
}

TEST_F(ArmingLockTest, AutoArmNeedsLowThrottleAfterRelease)
{
    // fixed_wing_auto_arm calls tryArm() by throttle, without a switch
    armingConfig_System.fixed_wing_auto_arm = true;
    throttleLow = false;
    fcSetConfiguratorLock(true);
    tryArm();
    EXPECT_FALSE(ARMING_FLAG(ARMED));

    fcSetConfiguratorLock(false);
    tryArm();
    EXPECT_FALSE(ARMING_FLAG(ARMED));

    throttleLow = true;
    step();
    throttleLow = false;
    tryArm();
    EXPECT_TRUE(ARMING_FLAG(ARMED));
}

TEST_F(ArmingLockTest, FlipsUnderTheLockDoNotCount)
{
    fcSetConfiguratorLock(true);
    flipSwitch(12);
    fcSetConfiguratorLock(false);
    setSwitch(false);

    // not level: only emergency arming gets past it
    stateFlags = MULTIROTOR;
    EXPECT_FALSE(setSwitch(true));
    EXPECT_FALSE(flipSwitch(8));
    EXPECT_TRUE(flipSwitch(1));
}

TEST_F(ArmingLockTest, ArmedAircraftTakesNoLock)
{
    setSwitch(true);
    EXPECT_FALSE(fcSetConfiguratorLock(true));
    EXPECT_TRUE(step());

    // The connection breaks. Later than the emergency re-arm allows, on the ground or in the air
    disarm(DISARM_SWITCH);
    setSwitch(false);
    nowMs += 10000;
    EXPECT_FALSE(step());
    EXPECT_FALSE(locked());
    EXPECT_TRUE(setSwitch(true));
}

TEST_F(ArmingLockTest, LockFiveSecondsAfterAnyDisarm)
{
    // Also where INAV does not see that the aircraft still flies
    for (disarmReason_e reason : {DISARM_SWITCH, DISARM_SWITCH_3D, DISARM_FAILSAFE, DISARM_LANDING}) {
        setSwitch(false);
        EXPECT_TRUE(setSwitch(true));
        disarm(reason);
        setSwitch(false);
        EXPECT_FALSE(fcSetConfiguratorLock(true));
        EXPECT_TRUE(setSwitch(true)) << reason;

        disarm(reason);
        setSwitch(false);
        nowMs += 5000;
        EXPECT_TRUE(fcSetConfiguratorLock(true));
        stillFlying = true;
        EXPECT_FALSE(setSwitch(true)) << reason;
        EXPECT_FALSE(flipSwitch(12));

        stillFlying = false;
        fcSetConfiguratorLock(false);
    }
}
