/*
 * Copyright (c) Contributors to the Open 3D Engine Project.
 * For complete copyright and license terms please see the LICENSE at the root of this distribution.
 *
 * SPDX-License-Identifier: Apache-2.0 OR MIT
 *
 */

#include <AzCore/Component/TickBus.h>
#include <AzCore/Debug/TraceMessageBus.h>
#include <AzCore/std/containers/vector.h>
#include <AzCore/std/string/string_view.h>
#include <AzTest/AzTest.h>
#include <ROS2/Clock/ROS2ClockRequestBus.h>
#include <ROS2/Sensor/Events/EventSourceAdapter.h>
#include <ROS2/Sensor/Events/SensorPacing.h>
#include <ROS2/Sensor/Events/TickBasedSource.h>
#include <cmath>

namespace UnitTest
{
    //! Clock whose ROS time the test sets, and that counts the warnings of TickBasedSource.
    class TestClock final
        : public ROS2::ROS2ClockRequestBus::Handler
        , public AZ::Debug::TraceMessageBus::Handler
    {
    public:
        static constexpr float ExpectedLoopTime = 0.01f;

        TestClock()
        {
            ROS2::ROS2ClockRequestBus::Handler::BusConnect();
            AZ::Debug::TraceMessageBus::Handler::BusConnect();
        }

        ~TestClock() override
        {
            AZ::Debug::TraceMessageBus::Handler::BusDisconnect();
            ROS2::ROS2ClockRequestBus::Handler::BusDisconnect();
        }

        void SetTime(double seconds)
        {
            const double wholeSeconds = std::floor(seconds);
            m_time.sec = static_cast<int32_t>(wholeSeconds);
            m_time.nanosec = static_cast<uint32_t>(std::lround((seconds - wholeSeconds) * 1e9));
        }

        AZ::Outcome<void, AZStd::string> AdjustTime([[maybe_unused]] const builtin_interfaces::msg::Time& time) override
        {
            return AZ::Failure(AZStd::string("not supported"));
        }

        bool AdjustTimeSec([[maybe_unused]] double time) override
        {
            return false;
        }

        builtin_interfaces::msg::Time GetROSTimestamp() const override
        {
            return m_time;
        }

        double GetROSTimestampSec() const override
        {
            return m_time.sec + m_time.nanosec * 1e-9;
        }

        void PublishTime() override
        {
        }

        float GetExpectedLoopTime() const override
        {
            return ExpectedLoopTime;
        }

        bool OnPreWarning(
            const char* window,
            [[maybe_unused]] const char* fileName,
            [[maybe_unused]] int line,
            [[maybe_unused]] const char* func,
            [[maybe_unused]] const char* message) override
        {
            if (AZStd::string_view(window) == "TickBasedSource")
            {
                ++m_warnings;
                return true;
            }
            return false;
        }

        int m_warnings = 0;

    private:
        builtin_interfaces::msg::Time m_time;
    };

    class TickBasedSourceTest : public ::testing::Test
    {
    protected:
        void SetUp() override
        {
            ASSERT_FALSE(ROS2::ROS2ClockRequestBus::HasHandlers());
            m_clock = AZStd::make_unique<TestClock>();
            m_adapter.SetFrequency(10.0f);
            m_adapter.SetPacing(ROS2::SensorPacing::SimulationTime);
            m_adaptedHandler = ROS2::TickBasedSource::AdaptedEventHandlerType(
                [this](float adaptedDeltaTime, [[maybe_unused]] float sourceDeltaTime)
                {
                    m_adaptedDeltaTimes.push_back(adaptedDeltaTime);
                });
            m_adapter.ConnectToAdaptedEvent(m_adaptedHandler);
            m_adapter.Start();
        }

        void TearDown() override
        {
            m_adapter.Stop();
            m_adaptedHandler.Disconnect();
            m_clock.reset();
        }

        //! Ticks at 100 frames per second of ROS time, from start for the given time.
        void Tick(double start, double seconds)
        {
            const int frames = static_cast<int>(std::lround(seconds * 100.0));
            for (int frame = 0; frame < frames; ++frame)
            {
                m_clock->SetTime(start + frame * 0.01);
                AZ::TickBus::Broadcast(&AZ::TickBus::Events::OnTick, TestClock::ExpectedLoopTime, AZ::ScriptTimePoint());
            }
        }

        AZStd::unique_ptr<TestClock> m_clock;
        ROS2::EventSourceAdapter<ROS2::TickBasedSource> m_adapter;
        ROS2::TickBasedSource::AdaptedEventHandlerType m_adaptedHandler;
        AZStd::vector<float> m_adaptedDeltaTimes;
    };

    TEST_F(TickBasedSourceTest, KeepsTheFrequencyWhenRosTimeGoesBack)
    {
        Tick(100.0, 5.0);
        // Rewound by 3 s, as when a rosbag providing /clock is played again from an earlier point.
        Tick(102.0, 5.0);
        EXPECT_EQ(m_clock->m_warnings, 1);
        EXPECT_NEAR(m_adaptedDeltaTimes.size(), 100, 1);
        for (const float adaptedDeltaTime : m_adaptedDeltaTimes)
        {
            EXPECT_GE(adaptedDeltaTime, 0.0f);
            EXPECT_LE(adaptedDeltaTime, 0.11f);
        }
    }
} // namespace UnitTest
