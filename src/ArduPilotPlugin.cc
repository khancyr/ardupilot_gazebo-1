/*
 * Copyright (C) 2016 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/
#include "ArduPilotPlugin.hh"

#include <rapidjson/stringbuffer.h>
#include <rapidjson/writer.h>

#include <gz/msgs/clock.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/laserscan.pb.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <sstream>
#include <utility>
#include <vector>

#include <gz/common/SignalHandler.hh>
#include <gz/msgs/Utility.hh>
#include <gz/sim/components/CustomSensor.hh>
#include <gz/sim/components/Imu.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/World.hh>
#include <gz/sim/Util.hh>
#include <gz/math/Filter.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/PID.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>

#include <sdf/sdf.hh>

#include "SocketUDP.hh"
#include "Util.hh"

#define DEBUG_JSON_IO 0

// MAX_MOTORS limits the maximum number of <control> elements that
// can be defined in the <plugin>.
#define MAX_MOTORS 255

// Range sensors are numbered by their <index>, from kRangeSensorIndexMin to
// kRangeSensorIndexMax, and sent to ArduPilot as rng_<index>: its JSON
// interface takes rng_1 to rng_6.
constexpr int kRangeSensorIndexMin = 1;
constexpr int kRangeSensorIndexMax = 6;
constexpr size_t kRangeSensorSlots =
    kRangeSensorIndexMax - kRangeSensorIndexMin + 1;

// Register plugin
GZ_ADD_PLUGIN(gz::sim::systems::ArduPilotPlugin,
              gz::sim::System,
              gz::sim::systems::ArduPilotPlugin::ISystemConfigure,
              gz::sim::systems::ArduPilotPlugin::ISystemPostUpdate,
              gz::sim::systems::ArduPilotPlugin::ISystemReset,
              gz::sim::systems::ArduPilotPlugin::ISystemPreUpdate)
// Add plugin alias so that we can refer to the plugin without the version
// namespace
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::ArduPilotPlugin, "ArduPilotPlugin")

/// \brief class Control is responsible for controlling a joint
class Control
{
  /// \brief Constructor
  public: Control()
  {
    // most of these coefficients are not used yet.
    this->rotorVelocitySlowdownSim = this->kDefaultRotorVelocitySlowdownSim;
    this->frequencyCutoff = this->kDefaultFrequencyCutoff;
    this->samplingRate = this->kDefaultSamplingRate;

    this->pid.Init(0.1, 0, 0, 0, 0, 1.0, -1.0);
  }

  public: ~Control() {}

  /// \brief The PWM channel used to command this control
  public: int channel = 0;

  /// \brief Next command to be applied to the joint
  public: double cmd = 0;

  /// \brief Velocity PID for motor control
  public: gz::math::PID pid;

  /// \brief The controller type
  ///
  /// Valid controller types are:
  ///   VELOCITY control velocity of joint
  ///   POSITION control position of joint
  ///   EFFORT control effort of joint
  ///   COMMAND control sends command to topic
  public: std::string type;

  /// \brief Use force controller
  public: bool useForce = true;

  /// \brief The name of the joint being controlled
  public: std::string jointName;

  /// \brief The name of the topic to forward this command
  public: std::string cmdTopic;

  /// \brief The joint being controlled
  public: gz::sim::Entity joint;

  /// \brief A multiplier to scale the raw input command
  public: double multiplier = 1.0;

  /// \brief An offset to shift the zero-point of the raw input command
  public: double offset = 0.0;

  /// \brief Lower bound of PWM input, has default (1000).
  ///
  /// The lower bound of PWM input should match SERVOX_MIN for this channel.
  public: double servo_min = 1000.0;

  /// \brief Upper limit of PWM input, has default (2000).
  ///
  /// The upper limit of PWM input should match SERVOX_MAX for this channel.
  public: double servo_max = 2000.0;

  /// Flag set to true when servos are ready to output (pwm != 0).
  public: bool outputReady = false;

  /// \brief Publisher for sending commands
  public: gz::transport::Node::Publisher pub;

  /// \brief unused coefficients
  public: double rotorVelocitySlowdownSim;
  public: double frequencyCutoff;
  public: double samplingRate;
  public: gz::math::OnePole<double> filter;

  public: static double kDefaultRotorVelocitySlowdownSim;
  public: static double kDefaultFrequencyCutoff;
  public: static double kDefaultSamplingRate;
};

double Control::kDefaultRotorVelocitySlowdownSim = 10.0;
double Control::kDefaultFrequencyCutoff = 5.0;
double Control::kDefaultSamplingRate = 0.2;

/////////////////////////////////////////////////
// Wrapper class to store callback functions
template <typename M>
class OnMessageWrapper
{
  /// \brief Callback function type definition
  public: typedef std::function<void(const M &)> callback_t;

  /// \brief Callback function
  public: callback_t callback;

  /// \brief Constructor
  public: OnMessageWrapper(const callback_t &_callback)
    : callback(_callback)
  {
  }

  /// \brief Callback function
  public: void OnMessage(const M &_msg)
  {
    if (callback)
    {
      callback(_msg);
    }
  }
};

typedef std::shared_ptr<OnMessageWrapper<
    gz::msgs::LaserScan>> RangeOnMessageWrapperPtr;

namespace gz
{
namespace sim
{
namespace systems
{
/////////////////////////////////////////////////
/// \brief What the state uses from an IMU message.
struct ArduPilotImuSample
{
  /// \brief Sim time of the sample (the message header stamp).
  std::chrono::steady_clock::duration stamp{0};

  /// \brief Angular velocity in the sensor frame.
  gz::math::Vector3d angularVel;

  /// \brief Linear acceleration in the sensor frame.
  gz::math::Vector3d linearAccel;
};

/////////////////////////////////////////////////
/// \brief How the state is written for ArduPilot, from the plugin's SDF.
struct ArduPilotJsonFormat
{
  /// \brief Transform from model orientation to x-forward and z-down.
  gz::math::Pose3d modelXYZToAirplaneXForwardZDown{0, 0, 0, GZ_PI, 0, 0};

  /// \brief Transform from world frame to NED frame.
  gz::math::Pose3d gazeboXYZToNED{0, 0, 0, GZ_PI, 0, 0};

  /// \brief Whether the simulation runs in lock-step with ArduPilot.
  bool lockStep{false};

  /// \brief Whether ArduPilot must not sync its time to the simulation.
  bool noTimeSync{true};
};

/////////////////////////////////////////////////
/// \brief Everything the state of a step needs but the IMU sample: read in
///        PostUpdate(), and written as JSON for ArduPilot with that sample.
struct ArduPilotStateSnapshot
{
  /// \brief Sim time of the step.
  std::chrono::steady_clock::duration simTime{0};

  /// \brief World pose of the IMU link.
  gz::math::Pose3d wldGToBdyG;

  /// \brief World linear velocity of the IMU link.
  gz::math::Vector3d velWldG;

  /// \brief World pose of the anemometer, if there is one.
  std::optional<gz::math::Pose3d> wldGToSnsG;

  /// \brief Apparent wind velocity in the anemometer frame, with
  ///        wldGToSnsG.
  gz::math::Vector3d windVelSnsG;

  /// \brief Range readings in m, rng_<kRangeSensorIndexMin> first, -1 for an
  ///        index with no sensor. The first rangeCount are sent.
  std::array<double, kRangeSensorSlots> ranges{};

  /// \brief Number of range readings sent.
  size_t rangeCount{0};

  /// \brief Write the state, with _imu, as the JSON ArduPilot reads into
  ///        _json. _buffer holds the JSON while it is written: pass one kept
  ///        between calls to reuse its memory.
  void WriteJson(const ArduPilotImuSample &_imu,
                 const ArduPilotJsonFormat &_format,
                 rapidjson::StringBuffer &_buffer,
                 std::string &_json) const;
};

/////////////////////////////////////////////////
/// \brief Sends the state of each step to ArduPilot with the IMU sample of
///        that step: the sample stamped with the step's sim time.
///
/// The state comes from PostUpdate() through OnStep(). The IMU system
/// publishes the sample from its own PostUpdate(), which runs concurrently,
/// and gz-transport delivers it on its delivery thread through OnImu().
/// Whichever comes second sends the state, while the step completes.
///
/// The IMU need not publish at every step. When it publishes none, the
/// state is sent with the latest sample: at once from PostUpdate() when
/// the IMU period shows that no sample can be stamped with the step's time
/// (see NoSampleAt()), else by the world clock of the next iteration
/// (OnClock()). gz-sim publishes the clock at the start
/// of each iteration, after every PostUpdate() of the previous one, and
/// gz-transport delivers a process's messages in publish order, on one
/// thread: when the clock arrives, the step's sample, if any, has arrived.
///
/// One mutex guards the sender and is held while a state is sent, so
/// states are written and sent one at a time, in step order. The sender
/// keeps ArduPilot's address and the last state sent, to resend it.
class ArduPilotStateSender
{
  /// \brief Send states on _sock, written in _format. _logPrefix starts
  ///        the sender's messages.
  public: ArduPilotStateSender(SocketUDP &_sock, std::string _logPrefix,
                               const ArduPilotJsonFormat &_format)
    : sock(_sock), logPrefix(std::move(_logPrefix)), format(_format)
  {
  }

  /// \brief The IMU sensor's update period, to warn of a stale sample.
  ///        Zero, the default, if it updates every step.
  public: void SetImuPeriod(const std::chrono::steady_clock::duration &_period)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->imuPeriod = _period;
  }

  /// \brief Send the states to ArduPilot at _address:_port, from the main
  ///        thread when a servo packet comes from a new address.
  public: void SetAddress(const std::string &_address, uint16_t _port)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->address = _address;
    this->port = _port;
  }

  /// \brief Send the last state again, from the main thread when ArduPilot
  ///        resent a servo frame or stopped answering.
  public: void Resend()
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->SendLast();
  }

  /// \brief Whether a state has been sent.
  public: bool HasState() const
  {
    return this->hasState;
  }

  /// \brief The state of a step, from PostUpdate().
  public: void OnStep(const ArduPilotStateSnapshot &_state)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->pending = _state;
    this->TrySend(false);
  }

  /// \brief An IMU sample, from the gz-transport delivery thread.
  public: void OnImu(const ArduPilotImuSample &_sample)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->imu = _sample;
    this->TrySend(false);
  }

  /// \brief The world clock, from the gz-transport delivery thread: a later
  ///        iteration has started, so the IMU published no sample for the
  ///        pending step.
  public: void OnClock(const std::chrono::steady_clock::duration &_simTime)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    if (this->pending && this->pending->simTime < _simTime)
    {
      this->TrySend(true);
    }
  }

  /// \brief The world was reset: forget the pending state and the IMU
  ///        sample, both of a step before the reset.
  public: void Reset()
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->pending.reset();
    this->imu.reset();
  }

  /// \brief Send nothing from now on. Returns once no send is running:
  ///        the plugin is being destroyed while gz-transport may still
  ///        deliver messages to the sender.
  public: void Stop()
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->pending.reset();
    this->stopped = true;
  }

  /// \brief Send the pending state if its IMU sample is in, or with the
  ///        latest sample if _fence. Without an IMU sample there is no
  ///        state, and a sample stamped after the pending step was
  ///        published before a world reset and delivered after it: wait for
  ///        a sample of the new timeline. The next step replaces a pending
  ///        state left waiting. Call with the mutex held.
  private: void TrySend(bool _fence)
  {
    if (!this->pending || !this->imu ||
        this->imu->stamp > this->pending->simTime)
    {
      return;
    }
    if (!_fence && this->imu->stamp != this->pending->simTime &&
        !this->NoSampleAt(this->pending->simTime))
    {
      return;
    }
    if (!this->stopped)
    {
      this->WarnIfStale(*this->pending, *this->imu);
      this->pending->WriteJson(*this->imu, this->format, this->buffer,
                               this->json);
      this->hasState = true;
      this->SendLast();
    }
    this->pending.reset();
  }

  /// \brief Warn once if _imu is a stale sample for _state. gz-sensors
  ///        publishes a sample at the first step at or after each multiple
  ///        of the IMU period, so a sample older than a few periods was
  ///        missed: the IMU topic is not the sensor's, or messages are
  ///        dropped. Call with the mutex held.
  private: void WarnIfStale(const ArduPilotStateSnapshot &_state,
                            const ArduPilotImuSample &_imu)
  {
    const auto imuAge = _state.simTime - _imu.stamp;
    if (this->staleImuReported || this->imuPeriod.count() <= 0 ||
        imuAge <= 3 * this->imuPeriod)
    {
      return;
    }
    this->staleImuReported = true;
    gzwarn << this->logPrefix << "IMU sample is "
           << std::chrono::duration<double, std::milli>(imuAge).count()
           << " ms old at time "
           << std::chrono::duration<double>(_state.simTime).count()
           << " s: sending states with stale IMU data. Reported once.\n";
  }

  /// \brief Whether the IMU publishes no sample stamped _simTime, known
  ///        from the latest sample and the IMU period. Call with the mutex
  ///        held.
  ///
  /// gz-sensors publishes a sample at the first step at or after each
  /// multiple of the IMU period, or, before gz-sensors 8.3.0, one period
  /// after the last sample. Either way, after a sample stamped S no sample
  /// is stamped before the multiple of the period that follows S, whether
  /// or not the samples after S have been delivered yet. The period is
  /// truncated to whole nanoseconds, which only moves that bound earlier:
  /// a state is never sent here before its own sample.
  private: bool NoSampleAt(
      const std::chrono::steady_clock::duration &_simTime) const
  {
    if (this->imuPeriod.count() <= 0 || this->imu->stamp > _simTime)
    {
      return false;
    }
    const auto nextSample =
        (this->imu->stamp / this->imuPeriod + 1) * this->imuPeriod;
    return _simTime < nextSample;
  }

  /// \brief Send the last state built, if any. Call with the mutex held.
  private: void SendLast()
  {
    // No state yet (no IMU message received): an empty datagram is not a
    // state, and ArduPilot reads it as nothing at all.
    if (this->stopped || this->json.empty())
    {
      return;
    }
#if DEBUG_JSON_IO
    auto bytes_sent =
#endif
    this->sock.sendto(this->json.c_str(), this->json.size(),
                      this->address.c_str(), this->port);
#if DEBUG_JSON_IO
    gzdbg << this->logPrefix << "sent " << bytes_sent << " bytes to "
          << this->address << ":" << this->port << "\n";
#endif
  }

  /// \brief Guards all members, held while sending.
  private: std::mutex mutex;

  /// \brief State of a step not sent yet.
  private: std::optional<ArduPilotStateSnapshot> pending;

  /// \brief Latest IMU sample.
  private: std::optional<ArduPilotImuSample> imu;

  /// \brief Socket the states are sent on.
  private: SocketUDP &sock;

  /// \brief Starts the sender's messages.
  private: const std::string logPrefix;

  /// \brief How the states are written.
  private: const ArduPilotJsonFormat format;

  /// \brief Holds the JSON while it is written, kept to reuse its memory.
  private: rapidjson::StringBuffer buffer;

  /// \brief The IMU sensor's update period, zero if every step.
  private: std::chrono::steady_clock::duration imuPeriod{0};

  /// \brief Set once a stale IMU sample has been reported.
  private: bool staleImuReported{false};

  /// \brief ArduPilot's address.
  private: std::string address;

  /// \brief ArduPilot's port.
  private: uint16_t port{0};

  /// \brief JSON of the last state sent.
  private: std::string json;

  /// \brief Set once a state has been sent.
  private: std::atomic<bool> hasState{false};

  /// \brief Set by Stop(): send nothing more.
  private: bool stopped{false};
};
}  // namespace systems
}  // namespace sim
}  // namespace gz

/////////////////////////////////////////////////
// Private data class
class gz::sim::systems::ArduPilotPluginPrivate
{
  /// \brief The model
  public: gz::sim::Model model{gz::sim::kNullEntity};

  /// \brief The entity representing the link containing the imu sensor.
  public: gz::sim::Entity imuLink{gz::sim::kNullEntity};

  /// \brief The model name;
  public: std::string modelName;

  /// \brief Start of each log message: the model name, as several
  ///        vehicles can run the plugin in one world.
  public: std::string LogPrefix() const
  {
    return "[" + this->modelName + "] ";
  }

  /// \brief The world
  public: gz::sim::World world{gz::sim::kNullEntity};

  /// \brief The world name;
  public: std::string worldName;

  /// \brief Array of controllers
  public: std::vector<Control> controls;

  /// \brief keep track of controller update sim-time.
  public: std::chrono::steady_clock::duration lastControllerUpdateTime{0};

  /// \brief Sends each step's state with the IMU sample of that step, made
  ///        at the end of Configure(). Shared with the IMU and clock
  ///        subscriptions, which hold it weakly, so they cannot reach a
  ///        destroyed plugin.
  public: std::shared_ptr<ArduPilotStateSender> stateSender;

  /// \brief Keep track of the time the last servo packet was received.
  public: std::chrono::steady_clock::duration lastServoPacketRecvTime{0};

  /// \brief Controller update mutex.
  public: std::mutex mutex;

  /// \brief Socket manager
  public: SocketUDP sock = SocketUDP(true, true);

  /// \brief The address for the flight dynamics model (i.e. this plugin)
  public: std::string fdm_address{"127.0.0.1"};

  /// \brief The address for the SITL flight controller - auto detected
  public: std::string fcu_address;

  /// \brief The port for the flight dynamics model
  public: uint16_t fdm_port_in{9002};

  /// \brief The port for the SITL flight controller - auto detected
  public: uint16_t fcu_port_out{0};

  /// \brief The name of the IMU sensor
  public: std::string imuName;

  /// \brief Set true to enforce lock-step simulation
  public: bool isLockStep{false};

  /// \brief Set true to prevent SITL from trying to sync with wall-time
  public: bool isNoTimeSync{true};

  /// \brief Set true if have 32 servo channels
  public: bool have32Channels{false};

  /// \brief Set true once Configure() has completed.
  ///
  /// Reset(), PreUpdate() and PostUpdate() do nothing until then, so a
  /// plugin that failed to configure (no model, no world, no socket)
  /// stays idle instead of running half-configured.
  public: bool configured{false};

  /// \brief Have we initialized subscription to the IMU data yet?
  public: bool imuInitialized{false};

  /// \brief We need an gz-transport Node to subscribe to IMU data
  public: gz::transport::Node node;

  // Range sensors

  /// \brief This mutex must be used when accessing ranges
  public: std::mutex rangeMsgMutex;

  /// \brief A copy of the most recently received range data
  public: std::vector<double> ranges;

  /// \brief Callbacks for each range sensor
  public: std::vector<RangeOnMessageWrapperPtr> rangeCbs;

  /// \brief This subscriber callback latches the most recently received
  /// data message for later use.
  ///
  /// \todo(anyone) using msgs::LaserScan as a proxy for msgs::SonarStamped
  public: void RangeCb(const gz::msgs::LaserScan &_msg, int _sensorIndex)
  {
    // Extract data
    double range_max = _msg.range_max();
    auto&& ranges = _msg.ranges();

    // If there is no return, the range should be greater than range_max
    double sample_min = 2.0 * range_max;
    for (auto&& range : ranges)
    {
      sample_min = std::min(
          sample_min, std::isinf(range) ? 2.0 * range_max : range);
    }

    // Aquire lock and update the range data
    std::lock_guard<std::mutex> lock(this->rangeMsgMutex);
    if (_sensorIndex < 0 ||
        static_cast<size_t>(_sensorIndex) >= this->ranges.size())
    {
      return;
    }
    this->ranges[static_cast<size_t>(_sensorIndex)] = sample_min;
  }

  // Anemometer

  /// \brief The entity representing the anemometer.
  public: gz::sim::Entity anemometerEntity{gz::sim::kNullEntity};

  /// \brief The name of the anemometer.
  public: std::string anemometerName;

  /// \brief This mutex must be used when accessing the anemometer.
  public: std::mutex anemometerMsgMutex;

  /// \brief Have we initialized subscription to the anemometer data yet?
  public: bool anemometerInitialized{false};

  /// \brief Has this plugin instance tried to find its anemometer yet?
  ///
  /// The lookup is attempted once per instance, so a missing or invalid
  /// anemometer is reported once rather than on every update.
  public: bool anemometerInitAttempted{false};

  /// \brief A copy of the most recently received apparent wind message.
  public: gz::msgs::Vector3d anemometerMsg;

  /// \brief Callback for the anemometer.
  public: void AnemometerCb(const gz::msgs::Vector3d &_msg,
                            const gz::transport::MessageInfo &_info)
  {
    // Ignore messages from other processes: another simulation on this host
    // and partition, with the same world and model names, publishes on the
    // same topic.
    if (!_info.IntraProcess())
    {
      return;
    }
    std::lock_guard<std::mutex> lock(this->anemometerMsgMutex);
    anemometerMsg = _msg;
  }

  /// \brief Pointer to an GPS sensor [optional]
  //  public: sensors::GpsSensorPtr gpsSensor;

  /// \brief Pointer to an Rangefinder sensor [optional]
  //  public: sensors::RaySensorPtr rangefinderSensor;

  /// \brief Set to true when the ArduPilot flight controller is online
  ///
  /// Set to false when Gazebo starts to prevent blocking, true when
  /// the ArduPilot controller is detected and online, and false if the
  /// connection to the ArduPilot controller times out.
  public: bool arduPilotOnline{false};

  /// \brief Number of consecutive missed ArduPilot controller messages
  public: int connectionTimeoutCount{0};

  /// \brief Max number of consecutive missed ArduPilot controller
  ///        messages before timeout. Without lock-step the controller
  ///        is then declared offline; with lock-step the last state
  ///        is resent and the simulation keeps waiting.
  public: int connectionTimeoutMaxCount{0};

  /// \brief Wall-clock time of the last servo frame accepted from
  ///        the ArduPilot controller.
  public: std::chrono::steady_clock::time_point lastServoFrameTime;

  /// \brief True once a lock-step wait for the ArduPilot controller
  ///        has been reported, so it is reported once per wait.
  public: bool lockStepWaitReported{false};

  /// \brief Report the start or the end of a lock-step wait for the
  ///        ArduPilot controller, once each, with the time since the
  ///        last servo frame.
  /// \param[in] _waiting True when a wait starts, false when it ends.
  public: void ReportLockStepWait(bool _waiting)
  {
    if (_waiting == this->lockStepWaitReported)
    {
      return;
    }
    this->lockStepWaitReported = _waiting;
    const auto waitedMs = std::chrono::duration_cast<
        std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - this->lastServoFrameTime).count();
    if (_waiting)
    {
      gzwarn << this->LogPrefix()
          << "No servo frame from ArduPilot for " << waitedMs
          << " ms, resending the last state."
          << " Lock-step: the simulation waits until ArduPilot answers.\n";
    }
    else
    {
      gzmsg << this->LogPrefix()
          << "ArduPilot answered again after " << waitedMs << " ms\n";
    }
  }


  /// \brief Last received frame rate from the ArduPilot controller
  public: uint16_t fcu_frame_rate{0};

  /// \brief Last received frame count from the ArduPilot controller
  public: uint32_t fcu_frame_count{UINT32_MAX};


  /// \brief A copy of the most recently received signal.
  public: int signal{0};

  /// \brief Signal handler.
  public: gz::common::SignalHandler sigHandler;

  /// \brief Signal handler callback.
  public: void OnSignal(int _sig)
  {
      gzdbg << this->LogPrefix() << "Plugin received signal[" << _sig  << "]\n";
      this->signal = _sig;
  }
};

/////////////////////////////////////////////////
gz::sim::systems::ArduPilotPlugin::ArduPilotPlugin()
  : dataPtr(new ArduPilotPluginPrivate())
{
}

/////////////////////////////////////////////////
gz::sim::systems::ArduPilotPlugin::~ArduPilotPlugin()
{
  // The state sender sends from gz-transport's delivery thread: stop it,
  // and wait for a send in progress, before the plugin goes.
  if (this->dataPtr->stateSender)
  {
    this->dataPtr->stateSender->Stop();
  }
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::Reset(const UpdateInfo &/*_info*/,
                                              EntityComponentManager &_ecm)
{
  if (!this->dataPtr->configured)
  {
    return;
  }

  // the pending state is of a step before the reset
  this->dataPtr->stateSender->Reset();

  if (!_ecm.EntityHasComponentType(this->dataPtr->imuLink,
      components::WorldPose::typeId))
  {
      _ecm.CreateComponent(this->dataPtr->imuLink,
          gz::sim::components::WorldPose());
  }
  if (!_ecm.EntityHasComponentType(this->dataPtr->imuLink,
      components::WorldLinearVelocity::typeId))
  {
      _ecm.CreateComponent(this->dataPtr->imuLink,
      gz::sim::components::WorldLinearVelocity());
  }

  // update velocity PID for controls and apply force to joint
  for (size_t i = 0; i < this->dataPtr->controls.size(); ++i)
  {
    gz::sim::components::JointForceCmd* jfcComp = nullptr;
    gz::sim::components::JointVelocityCmd* jvcComp = nullptr;
    if (this->dataPtr->controls[i].useForce ||
        this->dataPtr->controls[i].type == "EFFORT")
    {
      jfcComp = _ecm.Component<gz::sim::components::JointForceCmd>(
          this->dataPtr->controls[i].joint);
      if (jfcComp == nullptr)
      {
        jfcComp = _ecm.CreateComponent(this->dataPtr->controls[i].joint,
            gz::sim::components::JointForceCmd({0}));
      }
    }
    else if (this->dataPtr->controls[i].type == "VELOCITY")
    {
      jvcComp = _ecm.Component<gz::sim::components::JointVelocityCmd>(
          this->dataPtr->controls[i].joint);
      if (jvcComp == nullptr)
      {
        jvcComp = _ecm.CreateComponent(this->dataPtr->controls[i].joint,
            gz::sim::components::JointVelocityCmd({0}));
      }
    }
  }
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::Configure(
    const gz::sim::Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &_ecm,
    gz::sim::EventManager &/*&_eventMgr*/)
{
  // Make a clone so that we can call non-const methods
  sdf::ElementPtr sdfClone = _sdf->Clone();

  // How the states are written for ArduPilot
  ArduPilotJsonFormat jsonFormat;

  this->dataPtr->model = gz::sim::Model(_entity);
  if (!this->dataPtr->model.Valid(_ecm))
  {
    // log-prefix: there is no model to name
    gzerr << "ArduPilotPlugin should be attached to a model "
      << "entity. Failed to initialize." << "\n";
    return;
  }
  this->dataPtr->modelName = this->dataPtr->model.Name(_ecm);

  this->dataPtr->world = gz::sim::World(
      _ecm.EntityByComponents(components::World()));
  if (!this->dataPtr->world.Valid(_ecm))
  {
    gzerr << this->dataPtr->LogPrefix() << "World entity not found" <<std::endl;
    return;
  }
  if (this->dataPtr->world.Name(_ecm).has_value())
  {
    this->dataPtr->worldName = this->dataPtr->world.Name(_ecm).value();
  }

  // modelXYZToAirplaneXForwardZDown brings us from gazebo model frame:
  // x-forward, y-right, z-down
  // to the aerospace convention: x-forward, y-left, z-up
  if (sdfClone->HasElement("modelXYZToAirplaneXForwardZDown"))
  {
    jsonFormat.modelXYZToAirplaneXForwardZDown =
        sdfClone->Get<gz::math::Pose3d>("modelXYZToAirplaneXForwardZDown");
  }

  // gazeboXYZToNED: from gazebo model frame: x-forward, y-right, z-down
  // to the aerospace convention: x-forward, y-left, z-up
  if (sdfClone->HasElement("gazeboXYZToNED"))
  {
    jsonFormat.gazeboXYZToNED =
        sdfClone->Get<gz::math::Pose3d>("gazeboXYZToNED");
  }

  // Load control channel params
  this->LoadControlChannels(sdfClone, _ecm);

  // Load sensor params
  this->LoadImuSensors(sdfClone, _ecm);
  this->LoadGpsSensors(sdfClone, _ecm);
  this->LoadRangeSensors(sdfClone, _ecm);
  this->LoadWindSensors(sdfClone, _ecm);

  // Initialise sockets
  if (!InitSockets(sdfClone))
  {
    return;
  }

  // Number of consecutive missed servo frames, once ArduPilot is online,
  // before acting on it. Without lock-step, ArduPilot is then declared
  // offline and the motor commands are reset. With lock-step, the last
  // state is resent instead and the simulation keeps waiting for ArduPilot,
  // so this only sets how often the state is resent.
  this->dataPtr->connectionTimeoutMaxCount =
    sdfClone->Get("connectionTimeoutMaxCount", 10).first;

  // Enforce lock-step simulation (has default: false)
  this->dataPtr->isLockStep =
    sdfClone->Get("lock_step", this->dataPtr->isLockStep).first;

  // Prevent SITL attempting time-sync (has default: true)
  this->dataPtr->isNoTimeSync =
    sdfClone->Get("no_time_sync", this->dataPtr->isNoTimeSync).first;

  jsonFormat.lockStep = this->dataPtr->isLockStep;
  jsonFormat.noTimeSync = this->dataPtr->isNoTimeSync;

    this->dataPtr->have32Channels =
    sdfClone->Get("have_32_channels", false).first;

  // Add the signal handler
  this->dataPtr->sigHandler.AddCallback(
      std::bind(
        &gz::sim::systems::ArduPilotPluginPrivate::OnSignal,
        this->dataPtr.get(),
        std::placeholders::_1));

  // Sends the states to ArduPilot (see ArduPilotStateSender).
  this->dataPtr->stateSender = std::make_shared<ArduPilotStateSender>(
      this->dataPtr->sock, this->dataPtr->LogPrefix(), jsonFormat);

  this->dataPtr->configured = true;

  gzmsg << this->dataPtr->LogPrefix()
        << "ArduPilot ready to fly. The force will be with you" << "\n";
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::LoadControlChannels(
    sdf::ElementPtr _sdf,
    gz::sim::EntityComponentManager &_ecm)
{
  // per control channel
  sdf::ElementPtr controlSDF;
  if (_sdf->HasElement("control"))
  {
    controlSDF = _sdf->GetElement("control");
  }
  else if (_sdf->HasElement("rotor"))
  {
    gzwarn << this->dataPtr->LogPrefix()
           << "please deprecate <rotor> block, use <control> block instead.\n";
    controlSDF = _sdf->GetElement("rotor");
  }

  while (controlSDF)
  {
    Control control;

    if (controlSDF->HasAttribute("channel"))
    {
      control.channel =
        atoi(controlSDF->GetAttribute("channel")->GetAsString().c_str());
    }
    else if (controlSDF->HasAttribute("id"))
    {
      gzwarn << this->dataPtr->LogPrefix()
             <<  "please deprecate attribute id, use channel instead.\n";
      control.channel =
        atoi(controlSDF->GetAttribute("id")->GetAsString().c_str());
    }
    else
    {
      control.channel = static_cast<int>(this->dataPtr->controls.size());
      gzwarn << this->dataPtr->LogPrefix()
             <<  "id/channel attribute not specified, use order parsed ["
             << control.channel << "].\n";
    }

    if (controlSDF->HasElement("type"))
    {
      control.type = controlSDF->Get<std::string>("type");
    }
    else
    {
      gzerr << this->dataPtr->LogPrefix()
            <<  "Control type not specified,"
            << " using velocity control by default.\n";
      control.type = "VELOCITY";
    }

    if (control.type != "VELOCITY" &&
        control.type != "POSITION" &&
        control.type != "EFFORT" &&
        control.type != "COMMAND")
    {
      gzwarn << this->dataPtr->LogPrefix()
             << "Control type [" << control.type
             << "] not recognized, must be one of"
             << "VELOCITY, POSITION, EFFORT, COMMAND."
             << " default to VELOCITY.\n";
      control.type = "VELOCITY";
    }

    if (controlSDF->HasElement("useForce"))
    {
      control.useForce = controlSDF->Get<bool>("useForce");
    }

    if (controlSDF->HasElement("jointName"))
    {
      control.jointName = controlSDF->Get<std::string>("jointName");
    }
    else
    {
      gzerr << this->dataPtr->LogPrefix()
            << "Please specify a jointName,"
            << " where the control channel is attached.\n";
    }

    // Get the pointer to the joint.
    control.joint = JointByName(_ecm,
        this->dataPtr->model.Entity(), control.jointName);
    if (control.joint == gz::sim::kNullEntity)
    {
      gzerr << this->dataPtr->LogPrefix()
            << "Couldn't find specified joint ["
            << control.jointName << "]. This plugin will not run.\n";
      return;
    }

    // gz-sim has no position command component, so POSITION control only
    // works through the PID on the joint force.
    if (control.type == "POSITION" && !control.useForce)
    {
      gzerr << this->dataPtr->LogPrefix()
            << "channel[" << control.channel << "]: POSITION control of joint ["
            << control.jointName << "] needs <useForce>1</useForce>, "
            << "the channel is not used.\n";
      controlSDF = controlSDF->GetNextElement("control");
      continue;
    }

    // set up publisher if relaying the command
    if (control.type == "COMMAND")
    {
      if (controlSDF->HasElement("cmd_topic"))
      {
        control.cmdTopic = controlSDF->Get<std::string>("cmd_topic");
      }
      else
      {
        control.cmdTopic =
            "/world/" + this->dataPtr->worldName
          + "/model/" + this->dataPtr->modelName
          + "/joint/" + control.jointName + "/cmd";
        gzwarn << this->dataPtr->LogPrefix()
            << "Control type [" << control.type
            << "] requires a valid <cmd_topic>. Using default\n";
      }

      gzmsg << this->dataPtr->LogPrefix()
        << "Advertising on " << control.cmdTopic << ".\n";
      control.pub = this->dataPtr->
          node.Advertise<msgs::Double>(control.cmdTopic);
    }

    if (controlSDF->HasElement("multiplier"))
    {
      // overwrite turningDirection, deprecated.
      control.multiplier = controlSDF->Get<double>("multiplier");
    }
    else if (controlSDF->HasElement("turningDirection"))
    {
      gzwarn << this->dataPtr->LogPrefix()
             << "<turningDirection> is deprecated. Please use"
             << " <multiplier>. Map 'cw' to '-1' and 'ccw' to '1'.\n";
      std::string turningDirection = controlSDF->Get<std::string>(
          "turningDirection");
      // special cases mimic from controls_gazebo_plugins
      if (turningDirection == "cw")
      {
        control.multiplier = -1;
      }
      else if (turningDirection == "ccw")
      {
        control.multiplier = 1;
      }
      else
      {
        gzdbg << this->dataPtr->LogPrefix()
              << "not string, check turningDirection as float\n";
        control.multiplier = controlSDF->Get<double>("turningDirection");
      }
    }
    else
    {
      gzdbg << this->dataPtr->LogPrefix()
            << "channel[" << control.channel
            << "]: <multiplier> (or deprecated <turningDirection>)"
            << " not specified, "
            << " default to " << control.multiplier
            << " (or deprecated <turningDirection> 'ccw').\n";
    }

    if (controlSDF->HasElement("offset"))
    {
      control.offset = controlSDF->Get<double>("offset");
    }
    else
    {
      gzdbg << this->dataPtr->LogPrefix()
            << "channel[" << control.channel
            << "]: <offset> not specified, default to "
            << control.offset << "\n";
    }

    if (controlSDF->HasElement("servo_min"))
    {
      control.servo_min = controlSDF->Get<double>("servo_min");
    }
    else
    {
      gzdbg << this->dataPtr->LogPrefix()
            << "channel[" << control.channel
            << "]: <servo_min> not specified, default to "
            << control.servo_min << "\n";
    }

    if (controlSDF->HasElement("servo_max"))
    {
      control.servo_max = controlSDF->Get<double>("servo_max");
    }
    else
    {
      gzdbg << this->dataPtr->LogPrefix()
            << "channel[" << control.channel
            << "]: <servo_max> not specified, default to "
            << control.servo_max << "\n";
    }

    control.rotorVelocitySlowdownSim =
        controlSDF->Get("rotorVelocitySlowdownSim", 1).first;

    if (gz::math::equal(control.rotorVelocitySlowdownSim, 0.0))
    {
      gzwarn << this->dataPtr->LogPrefix()
             << "control for joint [" << control.jointName
             << "] rotorVelocitySlowdownSim is zero,"
             << " assume no slowdown.\n";
      control.rotorVelocitySlowdownSim = 1.0;
    }

    control.frequencyCutoff =
          controlSDF->Get("frequencyCutoff", control.frequencyCutoff).first;
    control.samplingRate =
          controlSDF->Get("samplingRate", control.samplingRate).first;

    // use gazebo::math::Filter
    control.filter.Fc(control.frequencyCutoff, control.samplingRate);

    // initialize filter to zero value
    control.filter.Set(0.0);

    // note to use this filter, do
    // stateFiltered = filter.Process(stateRaw);

    // Overload the PID parameters if they are available.
    double param;
    // carry over from ArduCopter plugin
    param = controlSDF->Get("vel_p_gain", control.pid.PGain()).first;
    control.pid.SetPGain(param);

    param = controlSDF->Get("vel_i_gain", control.pid.IGain()).first;
    control.pid.SetIGain(param);

    param = controlSDF->Get("vel_d_gain", control.pid.DGain()).first;
    control.pid.SetDGain(param);

    param = controlSDF->Get("vel_i_max", control.pid.IMax()).first;
    control.pid.SetIMax(param);

    param = controlSDF->Get("vel_i_min", control.pid.IMin()).first;
    control.pid.SetIMin(param);

    param = controlSDF->Get("vel_cmd_max", control.pid.CmdMax()).first;
    control.pid.SetCmdMax(param);

    param = controlSDF->Get("vel_cmd_min", control.pid.CmdMin()).first;
    control.pid.SetCmdMin(param);

    // new params, overwrite old params if exist
    param = controlSDF->Get("p_gain", control.pid.PGain()).first;
    control.pid.SetPGain(param);

    param = controlSDF->Get("i_gain", control.pid.IGain()).first;
    control.pid.SetIGain(param);

    param = controlSDF->Get("d_gain", control.pid.DGain()).first;
    control.pid.SetDGain(param);

    param = controlSDF->Get("i_max", control.pid.IMax()).first;
    control.pid.SetIMax(param);

    param = controlSDF->Get("i_min", control.pid.IMin()).first;
    control.pid.SetIMin(param);

    param = controlSDF->Get("cmd_max", control.pid.CmdMax()).first;
    control.pid.SetCmdMax(param);

    param = controlSDF->Get("cmd_min", control.pid.CmdMin()).first;
    control.pid.SetCmdMin(param);

    // set pid initial command
    control.pid.SetCmd(0.0);

    this->dataPtr->controls.push_back(control);
    controlSDF = controlSDF->GetNextElement("control");
  }
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::LoadImuSensors(
    sdf::ElementPtr _sdf,
    gz::sim::EntityComponentManager &/*_ecm*/)
{
    this->dataPtr->imuName =
        _sdf->Get("imuName", static_cast<std::string>("imu_sensor")).first;
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::LoadGpsSensors(
    sdf::ElementPtr /*_sdf*/,
    gz::sim::EntityComponentManager &/*_ecm*/)
{
  /*
  NOT MERGED IN MASTER YET
  // Get GPS
  std::string gpsName = _sdf->Get("imuName",
      static_cast<std::string>("gps_sensor")).first;
  std::vector<std::string> gpsScopedName =
      SensorScopedName(this->dataPtr->model, gpsName);
  if (gpsScopedName.size() > 1)
  {
    gzwarn << this->dataPtr->LogPrefix()
           << "multiple names match [" << gpsName << "] using first found"
           << " name.\n";
    for (unsigned k = 0; k < gpsScopedName.size(); ++k)
    {
      gzwarn << this->dataPtr->LogPrefix()
             << "  sensor " << k << " [" << gpsScopedName[k] << "].\n";
    }
  }

  if (gpsScopedName.size() > 0)
  {
    this->dataPtr->gpsSensor = std::dynamic_pointer_cast<sensors::GpsSensor>
      (sensors::SensorManager::Instance()->GetSensor(gpsScopedName[0]));
  }

  if (!this->dataPtr->gpsSensor)
  {
    if (gpsScopedName.size() > 1)
    {
      gzwarn << this->dataPtr->LogPrefix()
             << "first gps_sensor scoped name [" << gpsScopedName[0]
             << "] not found, trying the rest of the sensor names.\n";
      for (unsigned k = 1; k < gpsScopedName.size(); ++k)
      {
        this->dataPtr->gpsSensor =
            std::dynamic_pointer_cast<sensors::GpsSensor>
          (sensors::SensorManager::Instance()->GetSensor(gpsScopedName[k]));
        if (this->dataPtr->gpsSensor)
        {
          gzwarn << this->dataPtr->LogPrefix()
                 << "found [" << gpsScopedName[k] << "]\n";
          break;
        }
      }
    }

    if (!this->dataPtr->gpsSensor)
    {
      gzwarn << this->dataPtr->LogPrefix()
             << "gps_sensor scoped name [" << gpsName
             << "] not found, trying unscoped name.\n" << "\n";
      this->dataPtr->gpsSensor = std::dynamic_pointer_cast<sensors::GpsSensor>
        (sensors::SensorManager::Instance()->GetSensor(gpsName));
    }

    if (!this->dataPtr->gpsSensor)
    {
      gzwarn << this->dataPtr->LogPrefix()
             << "gps [" << gpsName
             << "] not found, skipping gps support.\n" << "\n";
    }
    else
    {
      gzwarn << this->dataPtr->LogPrefix()
             << "  found "  << " [" << gpsName << "].\n";
    }
  }
  */
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::LoadRangeSensors(
    sdf::ElementPtr _sdf,
    gz::sim::EntityComponentManager &/*_ecm*/)
{
    struct SensorIdentifier
    {
        std::string type;
        int index{0};
        std::string topic;
    };
    std::vector<SensorIdentifier> sensorIds;

    // read sensor elements
    sdf::ElementPtr sensorSdf;
    if (_sdf->HasElement("sensor"))
    {
        sensorSdf = _sdf->GetElement("sensor");
    }

    while (sensorSdf)
    {
        SensorIdentifier sensorId;
        bool valid = true;

        // <type> is required, but not used
        if (sensorSdf->HasElement("type"))
        {
            sensorId.type = sensorSdf->Get<std::string>("type");
        }
        else
        {
            gzwarn << this->dataPtr->LogPrefix()
                << "sensor element 'type' not specified.\n";
        }

        // <index> is required: kRangeSensorIndexMin to kRangeSensorIndexMax,
        // each used once
        if (sensorSdf->HasElement("index"))
        {
            sensorId.index = sensorSdf->Get<int>("index");
            if (sensorId.index < kRangeSensorIndexMin ||
                sensorId.index > kRangeSensorIndexMax)
            {
                gzerr << this->dataPtr->LogPrefix()
                    << "range sensor index [" << sensorId.index
                    << "] must be between " << kRangeSensorIndexMin
                    << " and " << kRangeSensorIndexMax << ", skipping.\n";
                valid = false;
            }
            for (const auto &other : sensorIds)
            {
                if (valid && other.index == sensorId.index)
                {
                    gzerr << this->dataPtr->LogPrefix()
                        << "range sensor index [" << sensorId.index
                        << "] is already used by topic [" << other.topic
                        << "], skipping.\n";
                    valid = false;
                }
            }
        }
        else
        {
            gzwarn << this->dataPtr->LogPrefix()
                << "sensor element 'index' not specified, skipping.\n";
            valid = false;
        }

        // <topic> is required
        if (sensorSdf->HasElement("topic"))
        {
            sensorId.topic = sensorSdf->Get<std::string>("topic");
        }
        else
        {
            gzwarn << this->dataPtr->LogPrefix()
                << "sensor element 'topic' not specified, skipping.\n";
            valid = false;
        }

        sensorSdf = sensorSdf->GetNextElement("sensor");
        if (!valid)
        {
            continue;
        }
        sensorIds.push_back(sensorId);

        gzmsg << this->dataPtr->LogPrefix() << "range "
            << "type: " << sensorId.type
            << ", index: " << sensorId.index
            << ", topic: " << sensorId.topic
            << "\n";
    }

    // One slot per index up to the largest, so that each sensor fills the
    // rng_<index> it names, before any message can arrive. Slots without
    // a sensor keep -1.
    size_t rangeSlots = 0;
    for (const auto &sensorId : sensorIds)
    {
        rangeSlots = std::max(rangeSlots,
            static_cast<size_t>(sensorId.index - kRangeSensorIndexMin + 1));
    }
    {
        std::lock_guard<std::mutex> lock(this->dataPtr->rangeMsgMutex);
        /// \todo(anyone) initalise ranges properly
        /// (AP convention for ignored value?)
        this->dataPtr->ranges.assign(rangeSlots, -1.0);
    }

    /// \todo(anyone) gazebo classic has different rules for generating
    /// topic names, gazebo sim would benefit from similar rules when providing
    /// topics names in sdf sensors elements.

    // get the topic prefix
    // std::string topicPrefix = "~/";
    // topicPrefix += this->dataPtr->modelName;
    // boost::replace_all(topicPrefix, "::", "/");

    // subscriptions
    for (auto &&sensorId : sensorIds)
    {
        /// \todo(anyone) see comment above re. topics
        /// fully qualified topic name
        /// std::string topicName = topicPrefix;
        /// topicName.append("/").append(sensorId.topic);
        std::string topicName = sensorId.topic;

        // Bind the sensor index to the callback function
        // (adjust from unit to zero offset)
        OnMessageWrapper<gz::msgs::LaserScan>::callback_t fn =
            std::bind(
                &gz::sim::systems::ArduPilotPluginPrivate::RangeCb,
                this->dataPtr.get(),
                std::placeholders::_1,
                sensorId.index - kRangeSensorIndexMin);

        // Wrap the std::function so we can register the callback
        auto callbackWrapper = RangeOnMessageWrapperPtr(
            new OnMessageWrapper<gz::msgs::LaserScan>(fn));

        auto callback = &OnMessageWrapper<gz::msgs::LaserScan>::OnMessage;

        // Subscribe to range sensor topic
        this->dataPtr->node.Subscribe(
            topicName, callback, callbackWrapper.get());

        this->dataPtr->rangeCbs.push_back(callbackWrapper);

        gzmsg << this->dataPtr->LogPrefix() << "subscribing to "
              << topicName << "\n";
    }
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::LoadWindSensors(
    sdf::ElementPtr _sdf,
    gz::sim::EntityComponentManager &/*_ecm*/)
{
    this->dataPtr->anemometerName =
        _sdf->Get("anemometer", static_cast<std::string>("")).first;
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm)
{
    if (!this->dataPtr->configured)
    {
        return;
    }

    // Per-instance flag: a function-local static would be shared by every
    // ArduPilotPlugin instance, so only the first vehicle in a multi-vehicle
    // world would set up its anemometer.
    if (!this->dataPtr->anemometerName.empty() &&
        !this->dataPtr->anemometerInitialized &&
        !this->dataPtr->anemometerInitAttempted)
    {
        this->dataPtr->anemometerInitAttempted = true;
        std::string anemometerTopicName;

        // try scoped names first
        auto entities = entitiesFromScopedName(
            this->dataPtr->anemometerName, _ecm, this->dataPtr->model.Entity());

        // fall-back to unscoped name
        if (entities.empty())
        {
          entities = EntitiesFromUnscopedName(
            this->dataPtr->anemometerName, _ecm, this->dataPtr->model.Entity());
        }

        if (!entities.empty())
        {
          if (entities.size() > 1)
          {
            gzwarn << this->dataPtr->LogPrefix()
                   << "Multiple anemometers with name ["
                   << this->dataPtr->anemometerName << "] found. "
                   << "Using the first one.\n";
          }

          // select first entity
          this->dataPtr->anemometerEntity = *entities.begin();

          // validate
          if (!_ecm.EntityHasComponentType(this->dataPtr->anemometerEntity,
              gz::sim::components::CustomSensor::typeId))
          {
            gzerr << this->dataPtr->LogPrefix() << "Entity with name ["
                  << this->dataPtr->anemometerName
                  << "] is not an anemometer.\n";
          }
          else
          {
            gzmsg << this->dataPtr->LogPrefix()
                  << "Found anemometer with name ["
                  << this->dataPtr->anemometerName
                  << "].\n";

            // verify the parent of the anemometer is a link.
            gz::sim::Entity parent = _ecm.ParentEntity(
                this->dataPtr->anemometerEntity);
            if (_ecm.EntityHasComponentType(parent,
                gz::sim::components::Link::typeId))
            {
                // Subscribe where the anemometer system publishes. It records
                // that topic in SensorTopic when it creates the sensor, which
                // may not have happened yet this step. Until then apply its
                // rule: the sensor's <topic> if set, else its scoped name +
                // "/anemometer".
                const auto *topicComp =
                    _ecm.Component<gz::sim::components::SensorTopic>(
                        this->dataPtr->anemometerEntity);
                if (topicComp != nullptr && !topicComp->Data().empty())
                {
                    anemometerTopicName = topicComp->Data();
                }
                else
                {
                    anemometerTopicName =
                        _ecm.Component<gz::sim::components::CustomSensor>(
                            this->dataPtr->anemometerEntity)->Data().Topic();
                    if (anemometerTopicName.empty())
                    {
                        anemometerTopicName = gz::sim::scopedName(
                            this->dataPtr->anemometerEntity, _ecm) +
                            "/anemometer";
                    }
                }

                gzdbg << this->dataPtr->LogPrefix()
                      << "Computed anemometers topic to be: "
                    << anemometerTopicName << ".\n";
            }
            else
            {
              gzerr << this->dataPtr->LogPrefix() << "Parent of anemometer ["
                    << this->dataPtr->anemometerName
                    << "] is not a link.\n";
            }
          }
        }
        else
        {
            gzerr << this->dataPtr->LogPrefix()
                  << "anemometer [" << this->dataPtr->anemometerName
                  << "] not found, windvane data will not be sent.\n";
        }

        // Only use the anemometer when a valid sensor was found. Otherwise
        // the plugin would subscribe to an empty topic and send windvane
        // data computed from the wrong entity.
        if (!anemometerTopicName.empty())
        {
            this->dataPtr->node.Subscribe(anemometerTopicName,
                &gz::sim::systems::ArduPilotPluginPrivate::AnemometerCb,
                this->dataPtr.get());

            // Make sure that the anemometer entity has WorldPose
            // and WorldLinearVelocity components, which we'll need later.
            enableComponent<components::WorldPose>(
                _ecm, this->dataPtr->anemometerEntity, true);
            enableComponent<components::WorldLinearVelocity>(
                _ecm, this->dataPtr->anemometerEntity, true);

            this->dataPtr->anemometerInitialized = true;
        }
        else
        {
            this->dataPtr->anemometerEntity = gz::sim::kNullEntity;
        }
    }

    // This lookup is done in PreUpdate() because in Configure() the model
    // is not attached to the world yet, so its scoped name is incomplete
    if (!this->dataPtr->imuInitialized)
    {
        // Set unconditionally because we're only going to try this once.
        this->dataPtr->imuInitialized = true;
        std::string imuTopicName;

        // The model must contain an imu sensor element:
        //  <sensor name="..." type="imu">
        //
        // Extract the following:
        //  - Sensor topic name: to subscribe to the imu data
        //  - Link containing the sensor: to get the pose to transform to
        //    the correct frame for ArduPilot

        // try scoped names first
        auto entities = entitiesFromScopedName(
            this->dataPtr->imuName, _ecm, this->dataPtr->model.Entity());

        // fall-back to unscoped name
        if (entities.empty())
        {
          entities = EntitiesFromUnscopedName(
            this->dataPtr->imuName, _ecm, this->dataPtr->model.Entity());
        }

        if (!entities.empty())
        {
          if (entities.size() > 1)
          {
            gzwarn << this->dataPtr->LogPrefix()
                   << "Multiple IMU sensors with name ["
                   << this->dataPtr->imuName << "] found. "
                   << "Using the first one.\n";
          }

          // select first entity
          gz::sim::Entity imuEntity = *entities.begin();

          // validate
          if (!_ecm.EntityHasComponentType(imuEntity,
              gz::sim::components::Imu::typeId))
          {
            gzerr << this->dataPtr->LogPrefix() << "Entity with name ["
                  << this->dataPtr->imuName
                  << "] is not an IMU sensor\n";
          }
          else
          {
            gzmsg << this->dataPtr->LogPrefix()
                  << "Found IMU sensor with name ["
                  << this->dataPtr->imuName
                  << "]\n";

            // verify the parent of the imu sensor is a link.
            gz::sim::Entity parent = _ecm.ParentEntity(imuEntity);
            if (_ecm.EntityHasComponentType(parent,
                gz::sim::components::Link::typeId))
            {
                this->dataPtr->imuLink = parent;

                const double imuRate = _ecm.Component<
                    gz::sim::components::Imu>(imuEntity)->Data().UpdateRate();
                if (imuRate > 0.0)
                {
                    this->dataPtr->stateSender->SetImuPeriod(
                        std::chrono::duration_cast<
                            std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(1.0 / imuRate)));
                }

                // Subscribe where the IMU system publishes. It records that
                // topic in SensorTopic when it creates the sensor, which may
                // not have happened yet this step. Until then apply its rule:
                // the sensor's <topic> if set, else its scoped name + "/imu".
                const auto *topicComp =
                    _ecm.Component<gz::sim::components::SensorTopic>(
                        imuEntity);
                if (topicComp != nullptr && !topicComp->Data().empty())
                {
                    imuTopicName = topicComp->Data();
                }
                else
                {
                    imuTopicName = _ecm.Component<gz::sim::components::Imu>(
                        imuEntity)->Data().Topic();
                    if (imuTopicName.empty())
                    {
                        imuTopicName = gz::sim::scopedName(
                            imuEntity, _ecm) + "/imu";
                    }
                }

                gzdbg << this->dataPtr->LogPrefix()
                      << "Computed IMU topic to be: "
                    << imuTopicName << std::endl;
            }
            else
            {
              gzerr << this->dataPtr->LogPrefix() << "Parent of IMU sensor ["
                    << this->dataPtr->imuName
                    << "] is not a link\n";
            }
          }
        }
        else
        {
            gzerr << this->dataPtr->LogPrefix()
                  << "imu_sensor [" << this->dataPtr->imuName
                  << "] not found, abort ArduPilot plugin." << "\n";
            return;
        }

        // The IMU samples and the world clock go to the state sender (see
        // ArduPilotStateSender). Messages from other processes are ignored:
        // another simulation on this host and partition, with the same
        // world and model names, publishes on the same topics.
        std::weak_ptr<ArduPilotStateSender> sender = this->dataPtr->stateSender;
        std::function<void(const gz::msgs::IMU &,
            const gz::transport::MessageInfo &)> imuCb =
            [sender](const gz::msgs::IMU &_msg,
                     const gz::transport::MessageInfo &_info)
        {
            auto stateSender = sender.lock();
            if (stateSender && _info.IntraProcess())
            {
                stateSender->OnImu(ArduPilotImuSample{
                    gz::msgs::Convert(_msg.header().stamp()),
                    gz::msgs::Convert(_msg.angular_velocity()),
                    gz::msgs::Convert(_msg.linear_acceleration())});
            }
        };
        std::function<void(const gz::msgs::Clock &,
            const gz::transport::MessageInfo &)> clockCb =
            [sender](const gz::msgs::Clock &_msg,
                     const gz::transport::MessageInfo &_info)
        {
            auto stateSender = sender.lock();
            if (stateSender && _info.IntraProcess())
            {
                stateSender->OnClock(gz::msgs::Convert(_msg.sim()));
            }
        };
        this->dataPtr->node.Subscribe(imuTopicName, imuCb);
        this->dataPtr->node.Subscribe("/world/" +
            gz::transport::TopicUtils::AsValidTopic(this->dataPtr->worldName) +
            "/clock", clockCb);

        // Make sure that the 'imuLink' entity has WorldPose
        // and WorldLinearVelocity components, which we'll need later.
        enableComponent<components::WorldPose>(
            _ecm, this->dataPtr->imuLink, true);
        enableComponent<components::WorldLinearVelocity>(
            _ecm, this->dataPtr->imuLink, true);
    }
    else
    {
        // Update the control surfaces.
        if (!_info.paused && _info.simTime >
            this->dataPtr->lastControllerUpdateTime)
        {
            if (this->dataPtr->isLockStep)
            {
                // Do not hold the step for ArduPilot until there is a state
                // to answer it with. There is none until the first IMU
                // sample has arrived; if the first servo packet lands before
                // that, blocking here waits on an ArduPilot that is itself
                // waiting on us -- it resends the same frame, there is no
                // state to answer the duplicate with, and since PostUpdate
                // never runs again no state is ever made: both sides wait
                // forever.
                while (!this->ReceiveServoPacket() &&
                    this->dataPtr->arduPilotOnline &&
                    this->dataPtr->stateSender->HasState())
                {
                    // SIGNINT should interrupt this loop.
                    if (this->dataPtr->signal != 0)
                    {
                        break;
                    }
                }
                this->dataPtr->lastServoPacketRecvTime = _info.simTime;
            }
            else if (this->ReceiveServoPacket())
            {
                this->dataPtr->lastServoPacketRecvTime = _info.simTime;
            }

            if (this->dataPtr->arduPilotOnline)
            {
                double dt =
                    std::chrono::duration_cast<std::chrono::duration<double> >(
                        _info.simTime - this->dataPtr->
                            lastControllerUpdateTime).count();
                this->ApplyMotorForces(dt, _ecm);
            }
        }
    }
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::PostUpdate(
    const gz::sim::UpdateInfo &_info,
    const gz::sim::EntityComponentManager &_ecm)
{
    if (!this->dataPtr->configured)
    {
        return;
    }

    // Read this step's state, to be sent with its IMU sample (see
    // ArduPilotStateSender).
    std::optional<ArduPilotStateSnapshot> state;
    {
        std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
        if (_info.paused ||
            _info.simTime <= this->dataPtr->lastControllerUpdateTime ||
            !this->dataPtr->arduPilotOnline)
        {
            return;
        }
        this->dataPtr->lastControllerUpdateTime = _info.simTime;

        const auto *worldPose = _ecm.Component<gz::sim::components::WorldPose>(
            this->dataPtr->imuLink);
        const auto *worldLinearVel =
            _ecm.Component<gz::sim::components::WorldLinearVelocity>(
                this->dataPtr->imuLink);
        if (worldPose == nullptr || worldLinearVel == nullptr)
        {
            return;
        }
        state.emplace();
        state->simTime = _info.simTime;
        state->wldGToBdyG = worldPose->Data();
        state->velWldG = worldLinearVel->Data();
        if (this->dataPtr->anemometerInitialized)
        {
            state->wldGToSnsG = gz::sim::worldPose(
                this->dataPtr->anemometerEntity, _ecm);
        }
    }
    if (state->wldGToSnsG)
    {
        std::lock_guard<std::mutex> lock(this->dataPtr->anemometerMsgMutex);
        state->windVelSnsG = gz::msgs::Convert(this->dataPtr->anemometerMsg);
    }
    {
        std::lock_guard<std::mutex> lock(this->dataPtr->rangeMsgMutex);
        state->rangeCount =
            std::min(kRangeSensorSlots, this->dataPtr->ranges.size());
        std::copy_n(this->dataPtr->ranges.begin(), state->rangeCount,
                    state->ranges.begin());
    }
    this->dataPtr->stateSender->OnStep(*state);
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::ResetPIDs()
{
  // Reset velocity PID for controls
  for (size_t i = 0; i < this->dataPtr->controls.size(); ++i)
  {
    this->dataPtr->controls[i].cmd = 0;
    // this->dataPtr->controls[i].pid.Reset();
  }
}

/////////////////////////////////////////////////
bool gz::sim::systems::ArduPilotPlugin::InitSockets(sdf::ElementPtr _sdf) const
{
    // get the fdm address if provided, otherwise default to localhost
    this->dataPtr->fdm_address =
        _sdf->Get("fdm_addr", static_cast<std::string>("127.0.0.1")).first;

    this->dataPtr->fdm_port_in = static_cast<uint16_t>(
        _sdf->Get("fdm_port_in", static_cast<uint32_t>(9002)).first);

    // output port configuration is automatic
    if (_sdf->HasElement("listen_addr")) {
        gzwarn << this->dataPtr->LogPrefix()
               << "Param <listen_addr> is deprecated,"
            << " connection is auto detected\n";
    }
    if (_sdf->HasElement("fdm_port_out")) {
        gzwarn << this->dataPtr->LogPrefix()
               << "Param <fdm_port_out> is deprecated,"
            << " connection is auto detected\n";
    }

    // the socket is created with the plugin, before Configure: report a
    // creation failure here, where the plugin can stop cleanly
    if (!this->dataPtr->sock.is_open())
    {
        gzerr << this->dataPtr->LogPrefix()
            << "failed to create the UDP socket, aborting plugin.\n";
        return false;
    }

    // bind the socket
    if (!this->dataPtr->sock.bind(this->dataPtr->fdm_address.c_str(),
        this->dataPtr->fdm_port_in))
    {
        gzerr << this->dataPtr->LogPrefix()
            << "failed to bind with "
            << this->dataPtr->fdm_address << ":" << this->dataPtr->fdm_port_in
            << " aborting plugin.\n";
        return false;
    }
    gzmsg << this->dataPtr->LogPrefix()
        << "flight dynamics model @ "
        << this->dataPtr->fdm_address << ":" << this->dataPtr->fdm_port_in
        << "\n";
    return true;
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::ApplyMotorForces(
    const double _dt,
    gz::sim::EntityComponentManager &_ecm)
{
  // update velocity PID for controls and apply force to joint
  for (size_t i = 0; i < this->dataPtr->controls.size(); ++i)
  {
    // skip servo output while not ready
    if (!this->dataPtr->controls[i].outputReady)
    {
      continue;
    }

    // Publish commands to be relayed to other plugins
    if (this->dataPtr->controls[i].type == "COMMAND")
    {
      msgs::Double cmd;
      cmd.set_data(this->dataPtr->controls[i].cmd);
      this->dataPtr->controls[i].pub.Publish(cmd);
      continue;
    }

    gz::sim::components::JointForceCmd* jfcComp = nullptr;
    gz::sim::components::JointVelocityCmd* jvcComp = nullptr;
    if (this->dataPtr->controls[i].useForce ||
        this->dataPtr->controls[i].type == "EFFORT")
    {
      jfcComp = _ecm.Component<gz::sim::components::JointForceCmd>(
          this->dataPtr->controls[i].joint);
      if (jfcComp == nullptr)
      {
        jfcComp = _ecm.CreateComponent(this->dataPtr->controls[i].joint,
            gz::sim::components::JointForceCmd({0}));
      }
    }
    else if (this->dataPtr->controls[i].type == "VELOCITY")
    {
      jvcComp = _ecm.Component<gz::sim::components::JointVelocityCmd>(
          this->dataPtr->controls[i].joint);
      if (jvcComp == nullptr)
      {
        jvcComp = _ecm.CreateComponent(this->dataPtr->controls[i].joint,
            gz::sim::components::JointVelocityCmd({0}));
      }
    }

    if (this->dataPtr->controls[i].useForce)
    {
      if (this->dataPtr->controls[i].type == "VELOCITY")
      {
        const double velTarget = this->dataPtr->controls[i].cmd /
          this->dataPtr->controls[i].rotorVelocitySlowdownSim;
        gz::sim::components::JointVelocity* vComp =
          _ecm.Component<gz::sim::components::JointVelocity>(
              this->dataPtr->controls[i].joint);
        if (vComp && !vComp->Data().empty())
        {
            const double vel = vComp->Data()[0];
            const double error = vel - velTarget;
            const double force = this->dataPtr->controls[i].pid.Update(
                error, std::chrono::duration<double>(_dt));
            jfcComp->Data()[0] = force;
        }
      }
      else if (this->dataPtr->controls[i].type == "POSITION")
      {
        const double posTarget = this->dataPtr->controls[i].cmd;
        gz::sim::components::JointPosition* pComp =
          _ecm.Component<gz::sim::components::JointPosition>(
              this->dataPtr->controls[i].joint);
        if (pComp && !pComp->Data().empty())
        {
            const double pos = pComp->Data()[0];
            const double error = pos - posTarget;
            const double force = this->dataPtr->controls[i].pid.Update(
                error, std::chrono::duration<double>(_dt));
            jfcComp->Data()[0] = force;
        }
      }
      else if (this->dataPtr->controls[i].type == "EFFORT")
      {
        const double force = this->dataPtr->controls[i].cmd;
        jfcComp->Data()[0] = force;
      }
      else
      {
        // do nothing
      }
    }
    else
    {
      if (this->dataPtr->controls[i].type == "VELOCITY")
      {
        jvcComp->Data()[0] = this->dataPtr->controls[i].cmd;
      }
      else if (this->dataPtr->controls[i].type == "EFFORT")
      {
        // An effort is a force (or torque) whether or not useForce is set:
        // only the JointForceCmd component is created for EFFORT controls.
        const double force = this->dataPtr->controls[i].cmd;
        jfcComp->Data()[0] = force;
      }
      else
      {
        // do nothing
      }
    }
  }
}

/////////////////////////////////////////////////
namespace
{
/// \brief Get a servo packet. Templated for 16 or 32 channel packets.
template<typename TServoPacket>
ssize_t getServoPacket(
  SocketUDP &_sock,
  std::string &_fcu_address,
  uint16_t &_fcu_port_out,
  uint32_t _waitMs,
  const std::string &_logPrefix,
  TServoPacket &_pkt
)
{
    ssize_t recvSize = _sock.recv(&_pkt, sizeof(TServoPacket), _waitMs);

    // drain the socket in the case we're backed up
    int counter = 0;
    while (true)
    {
        TServoPacket last_pkt;
        auto recvSize_last = _sock.recv(&last_pkt, sizeof(TServoPacket), 0ul);
        if (recvSize_last == -1)
        {
            break;
        }
        counter++;
        _pkt = last_pkt;
        recvSize = recvSize_last;
    }
    if (recvSize != -1)
    {
        _sock.get_client_address(_fcu_address, _fcu_port_out);
    }
    if (counter > 0)
    {
        gzwarn << _logPrefix
               << "Drained n packets: " << counter << "\n";
    }
    return recvSize;
}
}  // namespace

/////////////////////////////////////////////////
bool gz::sim::systems::ArduPilotPlugin::ReceiveServoPacket()
{
    // Added detection for whether ArduPilot is online or not.
    // If ArduPilot is detected (receive of fdm packet from someone),
    // then socket receive wait time is increased from 1ms to 1 sec
    // to accomodate network jitter.
    // If ArduPilot is not detected, receive call blocks for 1ms
    // on each call.
    // Once ArduPilot presence is detected, it takes this many
    // missed receives before declaring the FCS offline.

    uint32_t waitMs;
    if (this->dataPtr->arduPilotOnline)
    {
        // Increase timeout for recv once we detect a packet from ArduPilot FCS.
        // If this value is too high then it will block the main Gazebo
        // update loop and adversely affect the RTF.
        waitMs = 10;
    }
    else
    {
        // Otherwise skip quickly and do not set control force.
        waitMs = 1;
    }

    // 16 / 32 channel compatibility
    uint16_t pkt_magic{0};
    uint16_t pkt_frame_rate{0};
    uint32_t pkt_frame_count{0};
    std::array<uint16_t, 32> pkt_pwm;
    ssize_t recvSize{-1};
    // ArduPilotStateSender sends the state from other threads, to its own
    // copy of ArduPilot's address: receive into a copy, and pass a new
    // address on to the sender.
    std::string fcuAddress = this->dataPtr->fcu_address;
    uint16_t fcuPortOut = this->dataPtr->fcu_port_out;
    if (this->dataPtr->have32Channels)
    {
      servo_packet_32 pkt;
      recvSize = getServoPacket(
          this->dataPtr->sock,
          fcuAddress,
          fcuPortOut,
          waitMs,
          this->dataPtr->LogPrefix(),
          pkt);
      pkt_magic = pkt.magic;
      pkt_frame_rate = pkt.frame_rate;
      pkt_frame_count = pkt.frame_count;
      std::copy(std::begin(pkt.pwm), std::end(pkt.pwm), std::begin(pkt_pwm));
    }
    else
    {
      servo_packet_16 pkt;
      recvSize = getServoPacket(
          this->dataPtr->sock,
          fcuAddress,
          fcuPortOut,
          waitMs,
          this->dataPtr->LogPrefix(),
          pkt);
      pkt_magic = pkt.magic;
      pkt_frame_rate = pkt.frame_rate;
      pkt_frame_count = pkt.frame_count;
      std::copy(std::begin(pkt.pwm), std::end(pkt.pwm), std::begin(pkt_pwm));
    }
    if (recvSize != -1 && (fcuAddress != this->dataPtr->fcu_address ||
        fcuPortOut != this->dataPtr->fcu_port_out))
    {
        this->dataPtr->fcu_address = fcuAddress;
        this->dataPtr->fcu_port_out = fcuPortOut;
        this->dataPtr->stateSender->SetAddress(fcuAddress, fcuPortOut);
    }

    // didn't receive a packet, increment timeout count if online, then return
    if (recvSize == -1)
    {
        if (this->dataPtr->arduPilotOnline)
        {
            if (++this->dataPtr->connectionTimeoutCount >
            this->dataPtr->connectionTimeoutMaxCount)
            {
                this->dataPtr->connectionTimeoutCount = 0;

                // for lock-step resend last state rather than time out
                if (this->dataPtr->isLockStep)
                {
                    this->dataPtr->ReportLockStepWait(true);
                    this->dataPtr->stateSender->Resend();
                }
                else
                {
                    this->dataPtr->arduPilotOnline = false;
                    gzwarn << this->dataPtr->LogPrefix()
                        << "Broken ArduPilot connection,"
                        << " resetting motor control.\n";
                    this->ResetPIDs();
                }
            }
        }
        return false;
    }

#if DEBUG_JSON_IO
    int max_servo_channels = this->dataPtr->have32Channels ? 32 : 16;

    // debug: inspect sitl packet
    std::ostringstream oss;
    oss << "recv " << recvSize << " bytes from "
        << this->dataPtr->fcu_address << ":"
        << this->dataPtr->fcu_port_out << "\n";
    // oss << "magic: " << pkt_magic << "\n";
    // oss << "frame_rate: " << pkt_frame_rate << "\n";
    oss << "frame_count: " << pkt_frame_count << "\n";
    // oss << "pwm: [";
    // for (auto i=0; i<max_servo_channels - 1; ++i) {
    //     oss << pkt_pwm[i] << ", ";
    // }
    // oss << pkt_pwm[max_servo_channels - 1] << "]\n";
    gzdbg << this->dataPtr->LogPrefix() << "\n" << oss.str();
#endif

    // check magic, return if invalid
    constexpr uint16_t magic_16 = 18458;
    constexpr uint16_t magic_32 = 29569;
    uint16_t magic = this->dataPtr->have32Channels ? magic_32 : magic_16;
    if (magic != pkt_magic)
    {
        gzwarn << this->dataPtr->LogPrefix()
            << "Incorrect protocol magic "
            << pkt_magic << " should be "
            << magic << "\n";
        return false;
    }

    // the controller is online
    const bool wasOnline = this->dataPtr->arduPilotOnline;
    if (!wasOnline)
    {
        this->dataPtr->arduPilotOnline = true;

        gzmsg << this->dataPtr->LogPrefix()
            << "Connected to ArduPilot controller @ "
            << this->dataPtr->fcu_address << ":" << this->dataPtr->fcu_port_out
            << "\n";
    }

    // update frame rate
    this->dataPtr->fcu_frame_rate = pkt_frame_rate;

    // check for controller reset
    if (wasOnline && pkt_frame_count < this->dataPtr->fcu_frame_count)
    {
        // nothing to re-initialise: the frame count and FCU address are
        // updated from this packet, and its PWM replaces the motor commands
        gzwarn << this->dataPtr->LogPrefix()
            << "ArduPilot controller has reset\n";
    }

    // check for duplicate frame
    else if (pkt_frame_count == this->dataPtr->fcu_frame_count)
    {
        gzwarn << this->dataPtr->LogPrefix()
            << "Duplicate input frame (no. " << pkt_frame_count << ")\n";

        // for lock-step resend last state rather than ignore
        if (this->dataPtr->isLockStep)
        {
            this->dataPtr->stateSender->Resend();
        }

        return false;
    }

    // check for skipped frames
    else if (wasOnline
        && pkt_frame_count != this->dataPtr->fcu_frame_count + 1)
    {
        gzwarn << this->dataPtr->LogPrefix()
            << "Missed "
            << pkt_frame_count - this->dataPtr->fcu_frame_count - 1
            << " input frames\n";
    }

    // update frame count
    this->dataPtr->fcu_frame_count = pkt_frame_count;

    // reset the connection timeout so we don't accumulate
    this->dataPtr->connectionTimeoutCount = 0;

    // report the end of a lock-step wait, if one was reported
    this->dataPtr->ReportLockStepWait(false);
    this->dataPtr->lastServoFrameTime = std::chrono::steady_clock::now();

    this->UpdateMotorCommands(pkt_pwm);

    return true;
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotPlugin::UpdateMotorCommands(
    const std::array<uint16_t, 32> &_pwm)
{
    int max_servo_channels = this->dataPtr->have32Channels ? 32 : 16;

    // compute command based on requested motorSpeed
    for (unsigned i = 0; i < this->dataPtr->controls.size(); ++i)
    {
        // enforce limit on the number of <control> elements
        if (i < MAX_MOTORS)
        {
            if (this->dataPtr->controls[i].channel >= 0
                && this->dataPtr->controls[i].channel < max_servo_channels)
            {
                // convert pwm to raw cmd: [servo_min, servo_max] => [0, 1],
                // default is: [1000, 2000] => [0, 1]
                const double pwm = _pwm[static_cast<size_t>(
                    this->dataPtr->controls[i].channel)];
                const double pwm_min = this->dataPtr->controls[i].servo_min;
                const double pwm_max = this->dataPtr->controls[i].servo_max;
                const double multiplier = this->dataPtr->controls[i].multiplier;
                const double offset = this->dataPtr->controls[i].offset;

                // pwm = 0 => no servo output.
                if (pwm == 0)
                {
                  this->dataPtr->controls[i].outputReady = false;
                  this->dataPtr->controls[i].cmd = 0.0;
#if 0
                  gzdbg << this->dataPtr->LogPrefix() << "apply input chan["
                      << this->dataPtr->controls[i].channel
                      << "] to control chan[" << i
                      << "] with joint name ["
                      << this->dataPtr->controls[i].jointName
                      << "] vehicle not ready.\n";
#endif
                }
                else
                {
                  this->dataPtr->controls[i].outputReady = true;

                  // bound incoming cmd between 0 and 1
                  double raw_cmd = (pwm - pwm_min)/(pwm_max - pwm_min);
                  raw_cmd = gz::math::clamp(raw_cmd, 0.0, 1.0);
                  this->dataPtr->controls[i].cmd =
                      multiplier * (raw_cmd + offset);
#if 0
                  gzdbg << this->dataPtr->LogPrefix() << "apply input chan["
                      << this->dataPtr->controls[i].channel
                      << "] to control chan[" << i
                      << "] with joint name ["
                      << this->dataPtr->controls[i].jointName
                      << "] ready [" << this->dataPtr->controls[i].outputReady
                      << "] pwm [" << pwm
                      << "] raw cmd [" << raw_cmd
                      << "] adjusted cmd [" << this->dataPtr->controls[i].cmd
                      << "].\n";
#endif
                }
            }
            else
            {
                gzerr << this->dataPtr->LogPrefix()
                    << "control[" << i << "] channel ["
                    << this->dataPtr->controls[i].channel
                    << "] is outside the servo channel range [0, "
                    << max_servo_channels - 1
                    << "], control not applied.\n";
            }
        }
        else
        {
            gzerr << this->dataPtr->LogPrefix()
                << "too many motors, skipping [" << i
                << " > " << MAX_MOTORS << "].\n";
        }
    }
}

/////////////////////////////////////////////////
void gz::sim::systems::ArduPilotStateSnapshot::WriteJson(
    const ArduPilotImuSample &_imu,
    const ArduPilotJsonFormat &_format,
    rapidjson::StringBuffer &_buffer,
    std::string &_json) const
{
    // it is assumed that the imu orientation conforms to the
    // aircraft convention:
    //   x-forward
    //   y-right
    //   z-down

    // get linear acceleration
    const gz::math::Vector3d &linearAccel = _imu.linearAccel;

    // get angular velocity
    const gz::math::Vector3d &angularVel = _imu.angularVel;

    /*
      Gazebo versus ArduPilot frame conventions
      =========================================

      1. ArduPilot assumes an aircraft convention for body and world frames:

        ArduPilot world frame is: x-north, y-east, z-down (NED)
        ArduPilot body frame is:  x-forward, y-right, z-down

      2. The Gazebo frame convention is:

        Gazebo world frame is:    x-east, y-north, z-up (ENU)
        Gazebo body frame is:     x-forward, y-left, z-up

        Reference:
          https://gazebosim.org/api/gazebo/7.0/spherical_coordinates.html

        In some cases the Gazebo body frame may use a non-standard convention,
        for example the Zephyr delta wing model has x-left, y-back, z-up.

      3. The position and orientation provided to ArduPilot must be given as the
      transform from the Aircraft world frame to the Aircraft body frame.
      We denote this as:

        wldAToBdyA = ^{w_A}\xi_{b_A}

      By which we mean that a vector expressed in Aircraft body frame
      coordinates may be represented in Aircraft world frame coordinates by
      the transform:

        ^{wldA}v = ^{wldA}\xi_{bdyA} ^{bdyA}v
                 = ^{wldA}rot_{bdyA} ^{bdyA}v + ^{wldA}pos_{bdyA}

      i.e. a rotation from the world to body frame followed by a translation.

      Combining transforms
      ====================

      1. Gazebo supplies us with the transform from the Gazebo world frame
      to the Gazebo body frame (which we recall may be non-standard)

        wldGToBdyG = ^{wldG}\xi_{bdyG}

      2. The transform from the Aircraft world frame to the Gazebo world frame
      is fixed (provided Gazebo does not modify its convention)

        wldAToWldG = ^{wldA}\xi_{wldG} = Pose3d(0, 0, 0, -GZ_PI, 0, 0)

      Note that this is the inverse of the plugin parameter <gazeboXYZToNED>
      which tells us how to rotate a Gazebo world frame into an Aircraft
      world frame.

      3. The transform from the Aircraft body frame to the Gazebo body frame
      is denoted:

        bdyAToBdyG = ^{bdyA}\xi_{bdyG}

      This will typically be Pose3d(0, 0, 0, -GZ_PI, 0, 0) but in some cases
      will vary. For instance the Zephyr uses the transform
      Pose3d(0, 0, 0, -GZ_PI, 0, GZ_PI/2)

      Note this is also the inverse of the plugin parameter
      <modelXYZToAirplaneXForwardZDown> which tells us how to rotate a Gazebo
      model frame into an Aircraft body frame

      4. Finally we compose the transforms to get the one required for the
      ArduPilot JSON interface:

        ^{wldA}\xi_{bdyA} = ^{wldA}\xi_{wldG} * ^{wldG}\xi_{bdyG}
                          * (^{bdyA}\xi_{bdyG})^{-1}

      where we use:

        ^{bdyG}\xi_{bdyA} = (^{bdyA}\xi_{bdyG})^{-1}

      In C++ variables names this is:

        wldAToBdyA = wldAToWldG * wldGToBdyG * bdyAToBdyG.Inverse()
    */

    // position and orientation transform (Aircraft world to Aircraft body)
    gz::math::Pose3d bdyAToBdyG =
        _format.modelXYZToAirplaneXForwardZDown.Inverse();

    /// \todo(srmainwaring) check for error.
    /// The inverse may be incorrect. The error is not evident when using
    /// the transform from the original plugin:
    ///   <gazeboXYZToNED>0 0 0 GZ_PI 0 0</gazeboXYZToNED>
    /// but is when using the correct transform which is
    ///   <gazeboXYZToNED>0 0 0 GZ_PI 0 GZ_PI/2</gazeboXYZToNED>
    ///
    gz::math::Pose3d wldAToWldG = _format.gazeboXYZToNED.Inverse();
    // gz::math::Pose3d wldAToWldG = _format.gazeboXYZToNED;

    gz::math::Pose3d wldGToBdyG = this->wldGToBdyG;
    gz::math::Pose3d wldAToBdyA =
        wldAToWldG * wldGToBdyG * bdyAToBdyG.Inverse();

    // velocity transformation
    gz::math::Vector3d velWldG = this->velWldG;
    gz::math::Vector3d velWldA = wldAToWldG.Rot() * velWldG + wldAToWldG.Pos();

    // require the duration since sim start in seconds
    double timestamp =
        std::chrono::duration<double>(this->simTime).count();

    // Anemometer
    // AP_WindVane_SITL use apparent wind speed and dir in body frame.
    // WNDVN_SPEED_TYPE 11
    // WNDVN_TYPE       11
    double windSpdBdyA{0.0};
    double windDirBdyA{0.0};

    if (this->wldGToSnsG)
    {
        // Anemometer sensors reports apparent wind velocity in sensor frame.
        const gz::math::Vector3d &windVelSnsG = this->windVelSnsG;

        // sensor pose relative to the world frame
        const gz::math::Pose3d &wldGToSnsG = *this->wldGToSnsG;

        auto bdyAToWldA = wldAToBdyA.Inverse();
        auto bdyAToSnsG = bdyAToWldA * wldAToWldG * wldGToSnsG;

        // rotate to AP body (FRD) frame
        auto windVelBdyA = bdyAToSnsG.Rot().RotateVector(windVelSnsG);

        // speed and direction - consider only xy-components and switch sign
        // of direction (Gazebo specifies where wind is going to,
        // AruPilot expects where wind is from).
        double windXBdyA = windVelBdyA.X() * -1.0;
        double windYBdyA = windVelBdyA.Y() * -1.0;
        windSpdBdyA = std::sqrt(windXBdyA * windXBdyA + windYBdyA * windYBdyA);
        windDirBdyA = atan2(windYBdyA, windXBdyA);

        // gzdbg << "\nEuler angles:\n"
        //       << "bdyAToBdyG:  " << bdyAToBdyG.Rot().Euler() << "\n"
        //       << "Wind velocity:\n"
        //       << "windVelSnsG: " << windVelSnsG << "\n"
        //       << "windVelBdyA: " << windVelBdyA << "\n"
        //       << "Wind speed and direction:\n"
        //       << "windSpdBdyA: " << windSpdBdyA << "\n"
        //       << "windDirBdyA: " << windDirBdyA * 180 / GZ_PI <<  "\n"
        //       << "\n";
    }

    // build JSON document
    rapidjson::StringBuffer &s = _buffer;
    s.Clear();
    rapidjson::Writer<rapidjson::StringBuffer> writer(s);

    writer.StartObject();

    writer.Key("timestamp");
    writer.Double(timestamp);

    writer.Key("imu");
    writer.StartObject();
    writer.Key("gyro");
    writer.StartArray();
    writer.Double(angularVel.X());
    writer.Double(angularVel.Y());
    writer.Double(angularVel.Z());
    writer.EndArray();
    writer.Key("accel_body");
    writer.StartArray();
    writer.Double(linearAccel.X());
    writer.Double(linearAccel.Y());
    writer.Double(linearAccel.Z());
    writer.EndArray();
    writer.EndObject();

    writer.Key("position");
    writer.StartArray();
    writer.Double(wldAToBdyA.Pos().X());
    writer.Double(wldAToBdyA.Pos().Y());
    writer.Double(wldAToBdyA.Pos().Z());
    writer.EndArray();

    // ArduPilot quaternion convention: q[0] = 1 for identity.
    writer.Key("quaternion");
    writer.StartArray();
    writer.Double(wldAToBdyA.Rot().W());
    writer.Double(wldAToBdyA.Rot().X());
    writer.Double(wldAToBdyA.Rot().Y());
    writer.Double(wldAToBdyA.Rot().Z());
    writer.EndArray();

    writer.Key("velocity");
    writer.StartArray();
    writer.Double(velWldA.X());
    writer.Double(velWldA.Y());
    writer.Double(velWldA.Z());
    writer.EndArray();

    // Range sensor
    // rng_<index> for every slot: one per index up to the largest
    // configured, and slots without a sensor hold -1.
    for (size_t i = 0; i < this->rangeCount; ++i)
    {
      const std::string key =
          "rng_" + std::to_string(static_cast<int>(i) + kRangeSensorIndexMin);
      writer.Key(key.c_str());
      writer.Double(this->ranges[i]);
    }

    // Wind sensor
    if (this->wldGToSnsG)
    {
      writer.Key("windvane");
      writer.StartObject();
      writer.Key("direction");
      writer.Double(windDirBdyA);
      writer.Key("speed");
      writer.Double(windSpdBdyA);
      writer.EndObject();
    }

    // Set no time sync
    writer.Key("no_time_sync");
    writer.Bool(_format.noTimeSync);

    // Set no lockstep
    writer.Key("no_lockstep");
    writer.Bool(!_format.lockStep);

    writer.EndObject();

    // get JSON
    _json.assign("\n");
    _json.append(s.GetString(), s.GetSize());
    _json.push_back('\n');
}
