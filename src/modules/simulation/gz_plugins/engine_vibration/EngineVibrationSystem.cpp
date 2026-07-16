/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be used
 *    to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 ****************************************************************************/

#include "EngineVibrationSystem.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/transport/Node.hh>
#include <sdf/sdf.hh>

namespace custom
{
namespace
{
constexpr std::size_t kEngineCount{6};
constexpr std::size_t kOrderCount{4};
constexpr double kTwoPi{2.0 * M_PI};
constexpr double kRadPerSecToRpm{60.0 / kTwoPi};
constexpr double kRpmToRadPerSec{kTwoPi / 60.0};

std::vector<double> ParseList(const std::string &_value)
{
	std::string normalized = _value;
	std::replace(normalized.begin(), normalized.end(), ',', ' ');

	std::istringstream stream(normalized);
	std::vector<double> values;
	double value{};

	while (stream >> value) {
		values.push_back(value);
	}

	return values;
}

template<std::size_t N>
void ReadArray(const std::shared_ptr<const sdf::Element> &_sdf,
	       const std::string &_name, std::array<double, N> &_values)
{
	if (!_sdf->HasElement(_name)) {
		return;
	}

	const auto parsed = ParseList(_sdf->Get<std::string>(_name));

	if (parsed.size() != N) {
		gzwarn << "EngineVibrationSystem: <" << _name << "> requires "
		       << N << " values; retaining defaults.\n";
		return;
	}

	std::copy(parsed.begin(), parsed.end(), _values.begin());
}

void AddVector(gz::msgs::Vector3d *_message, const gz::math::Vector3d &_value)
{
	_message->set_x(_message->x() + _value.X());
	_message->set_y(_message->y() + _value.Y());
	_message->set_z(_message->z() + _value.Z());
}
} // namespace

class EngineVibrationSystemPrivate
{
public:
	void OnActuatorMessage(const gz::msgs::Actuators &_message)
	{
		std::lock_guard<std::mutex> lock(_mutex);

		for (std::size_t i = 0; i < kEngineCount; ++i) {
			_commandedOmega[i] = i < static_cast<std::size_t>(_message.velocity_size()) ?
				std::max(0.0, _message.velocity(static_cast<int>(i))) : 0.0;
		}
	}

	void OnImuMessage(const gz::msgs::IMU &_ideal)
	{
		std::array<double, kEngineCount> rpm{};
		std::array<double, kEngineCount> phase{};

		{
			std::lock_guard<std::mutex> lock(_mutex);
			rpm = _rpm;
			phase = _phase;
		}

		gz::math::Vector3d gyroVibration{0.0, 0.0, 0.0};
		gz::math::Vector3d accelVibration{0.0, 0.0, 0.0};

		for (std::size_t engine = 0; engine < kEngineCount; ++engine) {
			if (rpm[engine] <= _startRpm) {
				continue;
			}

			const double transitionWidth = std::max(1.0, 0.25 * _startRpm);
			const double gate = std::clamp((rpm[engine] - _startRpm) / transitionWidth, 0.0, 1.0);
			const double rpmRatio = std::max(0.0, rpm[engine] / _referenceRpm);
			const double speedScale = std::min(_maxAmplitudeScale,
							 std::pow(rpmRatio, _amplitudeExponent));
			const double azimuth = _engineAzimuthDeg[engine] * M_PI / 180.0;

			// Radial acceleration and tangential angular vibration provide
			// axis diversity while retaining a dominant vertical component.
			const gz::math::Vector3d accelDirection{
				_radialAccelCoupling * std::cos(azimuth),
				_radialAccelCoupling * std::sin(azimuth),
				1.0};
			const gz::math::Vector3d gyroDirection{
				-std::sin(azimuth),
				 std::cos(azimuth),
				 _yawGyroCoupling};

			for (std::size_t order = 0; order < kOrderCount; ++order) {
				const double wave = std::sin(
					static_cast<double>(order + 1) * phase[engine] +
					_phaseOffset[engine][order]);
				const double excitation = gate * speedScale * _engineScale[engine] *
					_orderAmplitude[order] * wave;

				gyroVibration += gz::math::Vector3d{
					_gyroScale[0] * gyroDirection.X(),
					_gyroScale[1] * gyroDirection.Y(),
					_gyroScale[2] * gyroDirection.Z()} * excitation;
				accelVibration += gz::math::Vector3d{
					_accelScale[0] * accelDirection.X(),
					_accelScale[1] * accelDirection.Y(),
					_accelScale[2] * accelDirection.Z()} * excitation;
			}
		}

		gz::msgs::IMU noisy = _ideal;
		AddVector(noisy.mutable_angular_velocity(), gyroVibration);
		AddVector(noisy.mutable_linear_acceleration(), accelVibration);
		_imuPublisher.Publish(noisy);
	}

	void Advance(double _dt)
	{
		if (_dt <= 0.0) {
			return;
		}

		std::lock_guard<std::mutex> lock(_mutex);
		const double wanderSigma = _rpmWanderStdDev * kRpmToRadPerSec;
		const double wanderTau = std::max(0.01, _rpmWanderCorrelationTime);

		for (std::size_t i = 0; i < kEngineCount; ++i) {
			const double tau = std::max(1e-4,
				_commandedOmega[i] > _omega[i] ? _timeConstantUp : _timeConstantDown);
			const double alpha = std::exp(-_dt / tau);
			_omega[i] = alpha * _omega[i] + (1.0 - alpha) * _commandedOmega[i];

			// Ornstein-Uhlenbeck frequency wander broadens ideal spectral lines.
			_wanderOmega[i] += -(_wanderOmega[i] / wanderTau) * _dt +
				wanderSigma * std::sqrt(2.0 * _dt / wanderTau) * _normal(_rng);
			const double phaseOmega = std::max(0.0, _omega[i] + _wanderOmega[i]);
			_phase[i] = std::remainder(_phase[i] + phaseOmega * _dt, kTwoPi);
			_rpm[i] = _omega[i] * kRadPerSecToRpm;
		}
	}

	void InitializeRandomParameters()
	{
		_rng.seed(_randomSeed);
		std::uniform_real_distribution<double> phaseDistribution{0.0, kTwoPi};
		std::uniform_real_distribution<double> scaleDistribution{
			1.0 - _engineAmplitudeVariation, 1.0 + _engineAmplitudeVariation};

		for (std::size_t engine = 0; engine < kEngineCount; ++engine) {
			_engineScale[engine] = scaleDistribution(_rng);

			for (std::size_t order = 0; order < kOrderCount; ++order) {
				_phaseOffset[engine][order] = phaseDistribution(_rng);
			}
		}
	}

	gz::transport::Node _node;
	gz::transport::Node::Publisher _imuPublisher;
	std::mutex _mutex;
	std::array<double, kEngineCount> _commandedOmega{};
	std::array<double, kEngineCount> _omega{};
	std::array<double, kEngineCount> _rpm{};
	std::array<double, kEngineCount> _phase{};
	std::array<double, kEngineCount> _wanderOmega{};
	std::array<double, kEngineCount> _engineScale{};
	std::array<std::array<double, kOrderCount>, kEngineCount> _phaseOffset{};

	std::array<double, kOrderCount> _orderAmplitude{0.35, 1.0, 0.50, 0.30};
	std::array<double, kEngineCount> _engineAzimuthDeg{-30.0, -90.0, -150.0, 150.0, 90.0, 30.0};
	std::array<double, 3> _gyroScale{0.010, 0.010, 0.006};
	std::array<double, 3> _accelScale{0.070, 0.070, 0.100};
	double _referenceRpm{3000.0};
	double _startRpm{500.0};
	double _timeConstantUp{0.75};
	double _timeConstantDown{0.75};
	double _amplitudeExponent{2.0};
	double _maxAmplitudeScale{6.0};
	double _rpmWanderStdDev{15.0};
	double _rpmWanderCorrelationTime{0.75};
	double _engineAmplitudeVariation{0.10};
	double _radialAccelCoupling{0.35};
	double _yawGyroCoupling{0.35};
	std::uint32_t _randomSeed{42};
	std::mt19937 _rng{_randomSeed};
	std::normal_distribution<double> _normal{0.0, 1.0};
};

EngineVibrationSystem::EngineVibrationSystem() :
	_data(std::make_unique<EngineVibrationSystemPrivate>())
{
}

EngineVibrationSystem::~EngineVibrationSystem() = default;

void EngineVibrationSystem::Configure(const gz::sim::Entity &_entity,
				      const std::shared_ptr<const sdf::Element> &_sdf,
				      gz::sim::EntityComponentManager &_ecm,
				      gz::sim::EventManager &/*_eventMgr*/)
{
	const gz::sim::Model model{_entity};

	if (!model.Valid(_ecm)) {
		gzerr << "EngineVibrationSystem must be attached to a model.\n";
		return;
	}

	const std::string modelName = model.Name(_ecm);
	const gz::sim::World world{gz::sim::worldEntity(_ecm)};
	const std::string worldName = world.Name(_ecm).value_or("default");
	std::string inputTopic = "/world/" + worldName + "/model/" + modelName +
		"/link/base_link/sensor/imu_ideal/imu";
	std::string motorTopic = "/model/" + modelName + "/command/motor_speed";
	const std::string outputTopic = "/world/" + worldName + "/model/" + modelName +
		"/link/base_link/sensor/imu_sensor/imu";

	_sdf->Get<std::string>("input_imu_topic", inputTopic, inputTopic);
	_sdf->Get<std::string>("motor_topic", motorTopic, motorTopic);
	_sdf->Get<double>("reference_rpm", _data->_referenceRpm, _data->_referenceRpm);
	_sdf->Get<double>("start_rpm", _data->_startRpm, _data->_startRpm);
	_sdf->Get<double>("time_constant_up", _data->_timeConstantUp, _data->_timeConstantUp);
	_sdf->Get<double>("time_constant_down", _data->_timeConstantDown, _data->_timeConstantDown);
	_sdf->Get<double>("amplitude_exponent", _data->_amplitudeExponent, _data->_amplitudeExponent);
	_sdf->Get<double>("max_amplitude_scale", _data->_maxAmplitudeScale, _data->_maxAmplitudeScale);
	_sdf->Get<double>("rpm_wander_stddev", _data->_rpmWanderStdDev, _data->_rpmWanderStdDev);
	_sdf->Get<double>("rpm_wander_correlation_time", _data->_rpmWanderCorrelationTime,
			  _data->_rpmWanderCorrelationTime);
	_sdf->Get<double>("engine_amplitude_variation", _data->_engineAmplitudeVariation,
			  _data->_engineAmplitudeVariation);
	_sdf->Get<double>("radial_accel_coupling", _data->_radialAccelCoupling,
			  _data->_radialAccelCoupling);
	_sdf->Get<double>("yaw_gyro_coupling", _data->_yawGyroCoupling, _data->_yawGyroCoupling);
	_sdf->Get<std::uint32_t>("random_seed", _data->_randomSeed, _data->_randomSeed);

	ReadArray(_sdf, "order_amplitudes", _data->_orderAmplitude);
	ReadArray(_sdf, "engine_azimuth_deg", _data->_engineAzimuthDeg);
	ReadArray(_sdf, "gyro_scale", _data->_gyroScale);
	ReadArray(_sdf, "accel_scale", _data->_accelScale);
	_data->InitializeRandomParameters();

	_data->_imuPublisher = _data->_node.Advertise<gz::msgs::IMU>(outputTopic);

	if (!_data->_node.Subscribe(inputTopic, &EngineVibrationSystemPrivate::OnImuMessage, _data.get())) {
		gzerr << "EngineVibrationSystem failed to subscribe to IMU topic [" << inputTopic << "].\n";
	}

	if (!_data->_node.Subscribe(motorTopic, &EngineVibrationSystemPrivate::OnActuatorMessage, _data.get())) {
		gzerr << "EngineVibrationSystem failed to subscribe to motor topic [" << motorTopic << "].\n";
	}

	gzmsg << "EngineVibrationSystem: [" << inputTopic << "] -> [" << outputTopic
	      << "], motor source [" << motorTopic << "].\n";
}

void EngineVibrationSystem::PreUpdate(const gz::sim::UpdateInfo &_info,
				      gz::sim::EntityComponentManager &/*_ecm*/)
{
	if (_info.paused) {
		return;
	}

	_data->Advance(std::chrono::duration<double>(_info.dt).count());
}
} // namespace custom

GZ_ADD_PLUGIN(
	custom::EngineVibrationSystem,
	gz::sim::System,
	custom::EngineVibrationSystem::ISystemConfigure,
	custom::EngineVibrationSystem::ISystemPreUpdate)
