// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
// Calibrated SO101 arm, with explicit torque changes and measured holding stops.
#include "so101_session.h"
#include "arm_session.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <thread>

namespace spacemit::manipulation::so101 {
namespace {
class So101Arm final : public Arm, public JointRecoveryFeedback {
public:
    So101Arm(DeviceConfig definition, std::shared_ptr<SharedSession> session)
        : definition_(std::move(definition)), session_(std::move(session)) {}

    ~So101Arm() override { Disconnect(); }

    ArmCapabilities GetCapabilities() const override {
        ArmCapabilities capabilities;
        capabilities.joint_point = true;
        capabilities.enable = true;
        capabilities.disable = true;
        capabilities.verified_hold = true;
        capabilities.single_joint_point = true;
        capabilities.minimum_speed_scale = kSpeedTickRadS / session_->Config().maximum_velocity;
        return capabilities;
    }

    void Connect() override {
        if (connected_) throw std::runtime_error("SO101 arm already connected");
        session_->Connect();
        connected_ = true;
        try {
            Read();
        } catch (...) {
            Disconnect();
            throw;
        }
    }

    void Disconnect() noexcept override {
        if (connected_) session_->Disconnect();
        connected_ = false;
    }

    ArmState Read() override {
        if (!connected_) throw std::runtime_error("SO101 arm disconnected");
        ArmState state;
        state.received_at = Clock::now();
        state.enabled = true;
        state.position_mode = true;
        const auto& settings = session_->Config();
        for (size_t i = 0; i < kArmJoints; ++i) {
            const auto sample = session_->Read(settings.ids[i]);
            if (settings.arm_calibrated) {
                const auto& calibration = settings.calibration[i];
                if (sample.offset != calibration.offset || sample.minimum > calibration.minimum ||
                        sample.maximum < calibration.maximum) {
                    throw std::runtime_error("SO101 motor " + std::to_string(settings.ids[i]) +
                            " calibration differs from the installed servo configuration");
                }
            }
            samples_[i] = sample;
            state.joints_rad.push_back(JointPosition(sample.position));
            state.enabled = state.enabled && sample.enabled;
            state.position_mode = state.position_mode && sample.position_mode;
            state.moving = state.moving || sample.moving;
            state.fault = state.fault || sample.fault;
            if (!state.firmware.empty()) state.firmware += ",";
            state.firmware += std::to_string(settings.ids[i]) + ":" + sample.firmware;
            const int minimum =
                    settings.arm_calibrated ? settings.calibration[i].minimum : sample.minimum;
            const int maximum =
                    settings.arm_calibrated ? settings.calibration[i].maximum : sample.maximum;
            state.controller_limits.push_back(
                    {JointPosition(minimum), JointPosition(maximum), settings.maximum_velocity, 0});
        }
        state.sample_id = ++sample_id_;
        state.source_time_s =
                std::chrono::duration<double>(state.received_at.time_since_epoch()).count();
        state.valid = true;
        state.joint_reference_verified = settings.arm_calibrated;
        if (std::chrono::duration<double>(Clock::now() - state.received_at).count() >
                definition_.maximum_age_s) {
            throw std::runtime_error("SO101 complete arm feedback exceeded maximum_age_s");
        }
        return state;
    }

    void Enable() override {
        RequireCalibration();
        const auto state = Read();
        CheckMode(state);
        const bool all_released = std::none_of(samples_.begin(), samples_.end(),
                [](const Sample& sample) { return sample.enabled; });
        const bool recovery_enabled = session_->Config().recover_start_position;
        if (recovery_enabled && !state.enabled && !all_released) {
            // Writing even a hold goal can energize a released STS servo.
            throw CommandRejected(
                    "SO101 startup recovery requires all five arm motors "
                    "enabled or all released; partial torque state");
        }
        const bool staging_released = recovery_enabled && all_released;
        std::array<int, kArmJoints> start{};
        std::vector<int> ticks;
        std::string outside;
        bool recovering = false;
        for (size_t i = 0; i < kArmJoints; ++i) {
            start[i] = samples_[i].position;
            ticks.push_back(start[i]);
            const auto joint = OutsideLimits(i, state.joints_rad[i], start[i]);
            if (joint.empty()) continue;
            if (recovery_enabled) {
                const auto goal = StartupRecoveryGoal(i, start[i]);
                if (goal) {
                    // Keep a hardware-valid measured start. The first planned move can
                    // bring it inside the software range without a separate small jog.
                    if (!InsideHardwareTravel(i, start[i])) ticks[i] = *goal;
                    recovering = true;
                    continue;
                }
            }
            if (!WithinRecoveryTolerance(i, start[i])) {
                outside += (outside.empty() ? "" : "; ") + joint;
            }
        }
        if (!outside.empty()) {
            throw CommandRejected("SO101 joints outside their limits: " + outside +
                    ". With torque released, move them inside by hand, or capture "
                    "the travel again");
        }
        if (state.enabled) {
            if (recovering) RecoverStart(start, ticks, StartupAction::WriteTargets);
            return;
        }
        // Stage measured holds and any inward recovery goals before enabling torque.
        session_->Target(Ids(), ticks, HoldVelocities());
        const auto prepared = Read();
        if (prepared.fault || !prepared.position_mode || (!staging_released && prepared.moving)) {
            throw std::runtime_error(
                    "SO101 mode, fault or motion state changed while preparing enable");
        }
        if (staging_released && prepared.enabled) {
            // STS3215 firmware can energize a released servo on a goal-position write.
            // All five goals are already active. Confirm their readback and bounded motion.
            RecoverStart(start, ticks, StartupAction::VerifyActiveTargets);
            return;
        }
        for (size_t i = 0; i < kArmJoints; ++i) {
            // Feetech can report an outstanding goal as moving before torque is on.
            if (staging_released && samples_[i].enabled) {
                throw std::runtime_error("SO101 partial torque enable while staging recovery: " +
                        definition_.joints[i].name);
            }
            if (samples_[i].goal_position != ticks[i]) {
                throw std::runtime_error(
                        "SO101 staged goal changed: " + definition_.joints[i].name);
            }
            if (std::abs(samples_[i].position - start[i]) > 2) {
                throw std::runtime_error("SO101 arm moved while preparing enable");
            }
            if (ticks[i] != start[i]) {
                if (StartupRecoveryGoal(i, samples_[i].position) != ticks[i]) {
                    throw std::runtime_error(
                            "SO101 startup recovery goal changed while preparing enable");
                }
                continue;
            }
            if (recovering && CanHoldStartupPosition(i, samples_[i].position)) continue;
            if (!OutsideLimits(i, prepared.joints_rad[i], samples_[i].position).empty() &&
                    !WithinRecoveryTolerance(i, samples_[i].position)) {
                throw std::runtime_error("SO101 arm left its enabled starting range");
            }
        }
        if (recovering) {
            RecoverStart(start, ticks, StartupAction::EnableTorque);
        } else {
            session_->Torque(Ids(), true);
            const auto after = Read();
            if (!after.enabled || after.fault)
                throw std::runtime_error("SO101 arm enable not confirmed");
        }
    }

    void Disable() override {
        Read();
        session_->Torque(Ids(), false);
        Read();
        for (const auto& sample : samples_) {
            if (sample.enabled) throw std::runtime_error("SO101 arm disable not confirmed");
        }
    }

    void Submit(const JointPoint& point) override {
        RequireCalibration();
        if (point.target_rad.size() != kArmJoints || !std::isfinite(point.speed_scale) ||
                point.speed_scale <= 0 || point.speed_scale > 1 || point.resend_interval_s != 0) {
            throw CommandRejected(
                    "SO101 requires five joints, speed_scale in (0,1], no resend interval");
        }
        if (point.speed_scale < GetCapabilities().minimum_speed_scale) {
            throw CommandRejected("SO101 speed is below one encoder tick per second");
        }
        std::vector<int> ticks;
        for (size_t i = 0; i < kArmJoints; ++i) {
            const int target = JointTicks(point.target_rad[i]);
            const auto outside = OutsideLimits(i, point.target_rad[i], target);
            if (!outside.empty()) throw CommandRejected("SO101 target outside limits: " + outside);
            ticks.push_back(target);
        }
        const auto state = Read();
        // The session decides whether a moving arm may take this target (it is settling from our
        // own command).
        if (!state.position_mode || state.fault) {
            throw CommandRejected("SO101 requires fault-free position-mode feedback");
        }
        if (!state.enabled)
            throw CommandRejected("SO101 arm torque is disabled; explicitly enable first");
        session_->Target(Ids(), ticks, Velocities(point.speed_scale));
    }

    void SubmitJoint(std::size_t joint_index, double target_rad, double speed_scale) override {
        RequireCalibration();
        if (joint_index >= kArmJoints || !std::isfinite(speed_scale) || speed_scale <= 0 ||
                speed_scale > 1) {
            throw CommandRejected("SO101 requires a valid joint index and speed_scale in (0,1]");
        }
        if (speed_scale < GetCapabilities().minimum_speed_scale) {
            throw CommandRejected("SO101 speed is below one encoder tick per second");
        }
        const int target = JointTicks(target_rad);
        const auto outside = OutsideLimits(joint_index, target_rad, target);
        if (!outside.empty()) throw CommandRejected("SO101 target outside limits: " + outside);
        const auto state = Read();
        if (!state.position_mode || state.fault) {
            throw CommandRejected("SO101 requires fault-free position-mode feedback");
        }
        if (!state.enabled)
            throw CommandRejected("SO101 arm torque is disabled; explicitly enable first");
        const auto& settings = session_->Config();
        // Other joints retain their controller goals, including the static error holding a load.
        session_->Target(
                {settings.ids[joint_index]}, {target}, {settings.maximum_velocity * speed_scale});
    }

    bool Hold() override {
        const auto initial = Read();
        if (!initial.enabled || !initial.position_mode || initial.fault) return false;
        std::vector<int> target;
        for (const auto& sample : samples_) target.push_back(sample.position);
        session_->Target(Ids(), target, HoldVelocities());
        const auto deadline = Clock::now() + std::chrono::seconds(1);
        size_t stationary = 0;
        auto previous = initial.joints_rad;
        while (Clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            const auto state = Read();
            bool still = state.enabled && state.position_mode && !state.fault && !state.moving;
            for (size_t i = 0; i < kArmJoints; ++i) {
                still = still && std::abs(state.joints_rad[i] - previous[i]) <= 0.0031;
            }
            stationary = still ? stationary + 1 : 0;
            if (stationary >= 2) return true;
            previous = state.joints_rad;
        }
        return false;
    }

private:
    void RequireCalibration() const {
        if (!session_->Config().arm_calibrated) {
            throw CommandRejected("SO101 arm_calibration is required before enabling or moving");
        }
    }

    void CheckMode(const ArmState& state) const {
        if (!state.position_mode || state.fault || state.moving) {
            throw CommandRejected("SO101 requires stationary, fault-free position-mode feedback");
        }
    }

    bool AllowsRecoveryPosition(std::size_t index, double radians) const override {
        if (index == kArmJoints - 1) {
            // Use the encoder sample directly: tick 4095 is valid feedback (+pi).
            const int position = samples_[index].position;
            return session_->Config().recover_start_position &&
                    radians == JointPosition(position) && InsideHardwareTravel(index, position);
        }
        return WithinRecoveryTolerance(index, JointTicks(radians));
    }

    bool WithinRecoveryTolerance(size_t index, int ticks) const {
        const auto& settings = session_->Config();
        const int tolerance = settings.enable_limit_tolerance_ticks;
        // The roll axis is represented as a full turn instead of a taught travel.
        if (tolerance == 0 || index == kArmJoints - 1) return false;
        const auto& calibration = settings.calibration[index];
        const auto& limits = definition_.joints[index];
        return ticks >= calibration.minimum + kEnableTravelReserveTicks &&
                ticks <= calibration.maximum - kEnableTravelReserveTicks &&
                JointPosition(ticks + tolerance) >= limits.minimum_rad &&
                JointPosition(ticks - tolerance) <= limits.maximum_rad;
    }

    std::optional<int> StartupRecoveryGoal(size_t index, int position) const {
        constexpr int kMaximumCorrectionTicks = 32;
        if (index == kArmJoints - 1) {
            // A roll outside its software limits can hold its measured encoder position.
            // Never generate a correction across the 0/4095 encoder boundary.
            if (InsideHardwareTravel(index, position)) return position;
            return std::nullopt;
        }
        const auto& calibration = session_->Config().calibration[index];
        const auto& feedback = samples_[index];
        const auto& limits = definition_.joints[index];
        int minimum = JointTicks(limits.minimum_rad);
        int maximum = JointTicks(limits.maximum_rad);
        if (JointPosition(minimum) < limits.minimum_rad) ++minimum;
        if (JointPosition(maximum) > limits.maximum_rad) --maximum;
        minimum = std::max({minimum, calibration.minimum, feedback.minimum});
        maximum = std::min({maximum, calibration.maximum, feedback.maximum});
        if (maximum - minimum < 2 * kEnableTravelReserveTicks) return std::nullopt;
        const int goal = std::clamp(
                position, minimum + kEnableTravelReserveTicks, maximum - kEnableTravelReserveTicks);
        if (std::abs(goal - position) > kMaximumCorrectionTicks) return std::nullopt;
        return goal;
    }

    bool InsideHardwareTravel(size_t index, int position) const {
        const auto& calibration = session_->Config().calibration[index];
        const auto& feedback = samples_[index];
        return position >= std::max(calibration.minimum, feedback.minimum) &&
                position <= std::min(calibration.maximum, feedback.maximum);
    }

    bool CanHoldStartupPosition(size_t index, int position) const {
        return InsideHardwareTravel(index, position) &&
                (OutsideLimits(index, JointPosition(position), position).empty() ||
                        StartupRecoveryGoal(index, position).has_value());
    }

    enum class StartupAction { WriteTargets, EnableTorque, VerifyActiveTargets };

    void CheckStartupTargets(
            const std::array<int, kArmJoints>& start, const std::vector<int>& goals) const {
        for (size_t i = 0; i < kArmJoints; ++i) {
            if (samples_[i].goal_position != goals[i]) {
                throw std::runtime_error(
                        "SO101 startup goal changed: " + definition_.joints[i].name);
            }
            const int low = std::min(start[i], goals[i]);
            const int high = std::max(start[i], goals[i]);
            if (samples_[i].position < low - 2 || samples_[i].position > high + 2) {
                throw std::runtime_error("SO101 startup recovery left its expected path: " +
                        definition_.joints[i].name);
            }
        }
    }

    void RecoverStart(const std::array<int, kArmJoints>& start, const std::vector<int>& goals,
            StartupAction action) {
        try {
            switch (action) {
                case StartupAction::WriteTargets:
                    session_->Target(Ids(), goals, HoldVelocities());
                    break;
                case StartupAction::EnableTorque:
                    session_->Torque(Ids(), true);
                    break;
                case StartupAction::VerifyActiveTargets:
                    CheckStartupTargets(start, goals);
                    break;
            }
            const auto deadline = Clock::now() + std::chrono::seconds(3);
            int stationary_samples = 0;
            auto previous = start;
            while (Clock::now() < deadline) {
                const auto state = Read();
                if (!state.enabled || !state.position_mode || state.fault) {
                    throw std::runtime_error(
                            "SO101 startup recovery lost healthy enabled feedback");
                }
                CheckStartupTargets(start, goals);
                bool at_goal = !state.moving;
                for (size_t i = 0; i < kArmJoints; ++i) {
                    const int position = samples_[i].position;
                    at_goal = at_goal && std::abs(position - previous[i]) <= 1 &&
                            CanHoldStartupPosition(i, position);
                    previous[i] = position;
                }
                if (at_goal && ++stationary_samples == 3) {
                    std::vector<int> hold(previous.begin(), previous.end());
                    if (hold != goals) session_->Target(Ids(), hold, HoldVelocities());
                    return;
                }
                if (!at_goal) stationary_samples = 0;
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            }
            std::string detail;
            for (size_t i = 0; i < kArmJoints; ++i) {
                const auto& sample = samples_[i];
                if (start[i] != goals[i] || !CanHoldStartupPosition(i, sample.position)) {
                    detail += "; " + definition_.joints[i].name +
                            " measured=" + std::to_string(sample.position) +
                            " ticks, goal=" + std::to_string(goals[i]) +
                            " ticks, moving=" + (sample.moving ? "true" : "false");
                }
            }
            throw std::runtime_error(
                    "SO101 startup did not confirm a stationary hold within the "
                    "hardware travel" +
                    detail);
        } catch (...) {
            // Stop at the closest position the controller can hold after a partial recovery.
            try {
                Read();
                // A goal write may itself turn torque on. Only hold healthy, energized axes.
                for (size_t i = 0; i < kArmJoints; ++i) {
                    const auto& sample = samples_[i];
                    if (!sample.enabled || !sample.position_mode || sample.fault) continue;
                    session_->Target({session_->Config().ids[i]},
                            {std::clamp(sample.position, sample.minimum, sample.maximum)},
                            {std::min(session_->Config().maximum_velocity, 0.05)});
                }
            } catch (...) {
                throw std::runtime_error(
                        "SO101 startup recovery failed; holding stop could not be sent");
            }
            throw;
        }
    }

    // Empty when the position is within both the configured limits and the calibrated travel;
    // otherwise the joint, its position and the allowed range, in degrees.
    std::string OutsideLimits(size_t index, double radians, int ticks) const {
        const auto& limit = definition_.joints[index];
        const auto& calibration = session_->Config().calibration[index];
        if (std::isfinite(radians) && radians >= limit.minimum_rad &&
                radians <= limit.maximum_rad && ticks >= calibration.minimum &&
                ticks <= calibration.maximum) {
            return "";
        }
        constexpr double kDegree = 180 / 3.14159265358979323846;
        const double low = std::max(limit.minimum_rad, JointPosition(calibration.minimum));
        const double high = std::min(limit.maximum_rad, JointPosition(calibration.maximum));
        std::ostringstream text;
        text.setf(std::ios::fixed);
        text.precision(1);
        text << limit.name << " at " << radians * kDegree << " deg, allowed " << low * kDegree;
        text << ".." << high * kDegree << " deg";
        return text.str();
    }

    std::vector<uint8_t> Ids() const {
        const auto& ids = session_->Config().ids;
        return {ids.begin(), ids.end()};
    }

    std::vector<double> Velocities(double scale) const {
        return std::vector<double>(kArmJoints, session_->Config().maximum_velocity * scale);
    }

    std::vector<double> HoldVelocities() const {
        return std::vector<double>(kArmJoints, std::min(session_->Config().maximum_velocity, 0.05));
    }

    DeviceConfig definition_;
    std::shared_ptr<SharedSession> session_;
    std::array<Sample, kArmJoints> samples_{};
    bool connected_ = false;
    uint64_t sample_id_ = 0;
};
}  // namespace

std::unique_ptr<Arm> MakeArm(
        const DeviceConfig& definition, std::shared_ptr<SharedSession> session) {
    return std::make_unique<So101Arm>(definition, std::move(session));
}
}  // namespace spacemit::manipulation::so101
