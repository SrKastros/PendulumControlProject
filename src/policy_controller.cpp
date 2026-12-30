#include "pendulum/policy_controller.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <utility>

namespace pendulum {
namespace {

constexpr const char* kFormat = "pendulum-policy-1";

Eigen::VectorXd readVector(const nlohmann::json& json) {
    Eigen::VectorXd result(static_cast<Eigen::Index>(json.size()));
    for (std::size_t i = 0; i < json.size(); ++i) {
        result(static_cast<Eigen::Index>(i)) = json.at(i).get<double>();
    }
    return result;
}

Eigen::MatrixXd readMatrix(const nlohmann::json& json) {
    const std::size_t columns = json.at(0).size();
    Eigen::MatrixXd result(static_cast<Eigen::Index>(json.size()),
                           static_cast<Eigen::Index>(columns));
    for (std::size_t r = 0; r < json.size(); ++r) {
        if (json.at(r).size() != columns) {
            throw std::runtime_error("a layer has rows of different length");
        }
        result.row(static_cast<Eigen::Index>(r)) = readVector(json.at(r)).transpose();
    }
    return result;
}

ControlMode readMode(const std::string& name) {
    for (const ControlMode mode :
         {ControlMode::Torque, ControlMode::Velocity, ControlMode::Position}) {
        if (name == controlModeName(mode)) {
            return mode;
        }
    }
    throw std::runtime_error("unknown mode " + name);
}

Activation readActivation(const std::string& name) {
    if (name == "elu") {
        return Activation::Elu;
    }
    if (name == "tanh") {
        return Activation::Tanh;
    }
    if (name == "relu") {
        return Activation::Relu;
    }
    throw std::runtime_error("unknown activation " + name);
}

double activate(Activation activation, double x) {
    switch (activation) {
        case Activation::Elu:
            return x > 0.0 ? x : std::expm1(x);
        case Activation::Tanh:
            return std::tanh(x);
        case Activation::Relu:
            return std::max(x, 0.0);
    }
    return x;
}

}  // namespace

PolicyNetwork PolicyNetwork::load(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open policy file " + path);
    }
    try {
        const nlohmann::json json = nlohmann::json::parse(file);
        if (json.at("format").get<std::string>() != kFormat) {
            throw std::runtime_error("unknown format");
        }
        PolicyNetwork result;
        result.mode = readMode(json.at("mode").get<std::string>());
        result.activation = readActivation(json.at("activation").get<std::string>());
        result.mean = readVector(json.at("observation_mean"));
        result.deviation = readVector(json.at("observation_deviation"));
        result.period = json.at("period").get<double>();
        for (const auto& layer : json.at("layers")) {
            result.layers.push_back({readMatrix(layer.at("weight")), readVector(layer.at("bias"))});
        }
        return result;
    } catch (const std::exception& error) {
        throw std::runtime_error("policy file " + path + ": " + error.what());
    }
}

PolicyController::PolicyController(PolicyNetwork network, const TorqueLimits<2>& limits,
                                   double period)
    : network_(std::move(network)), limits_(limits), period_(period), input_(kObservations) {
    limits_.validate();
    if (std::abs(network_.period - period) > 1e-9) {
        throw std::invalid_argument("the policy was trained for another control period");
    }
    bool good = network_.mean.size() == kObservations &&
                network_.deviation.size() == kObservations && network_.mean.allFinite() &&
                network_.deviation.allFinite() && (network_.deviation.array() > 0.0).all() &&
                !network_.layers.empty();
    Eigen::Index inputs = kObservations;
    for (const PolicyNetwork::Layer& layer : network_.layers) {
        good = good && layer.weight.cols() == inputs && layer.bias.size() == layer.weight.rows() &&
               layer.weight.allFinite() && layer.bias.allFinite();
        inputs = layer.weight.rows();
        outputs_.emplace_back(Eigen::VectorXd::Zero(inputs));
    }
    if (!good || inputs != 2) {
        throw std::invalid_argument("the policy does not fit this robot");
    }
}

void PolicyController::reset() {
    integral_.setZero();
    action_.setZero();
}

void PolicyController::evaluate() {
    input_ = (observation_ - network_.mean).cwiseQuotient(network_.deviation);
    const Eigen::VectorXd* previous = &input_;
    for (std::size_t i = 0; i < network_.layers.size(); ++i) {
        const PolicyNetwork::Layer& layer = network_.layers[i];
        Eigen::VectorXd& output = outputs_[i];
        output = layer.bias;
        output.noalias() += layer.weight * *previous;
        if (i + 1 < network_.layers.size()) {
            for (double& value : output) {
                value = activate(network_.activation, value);
            }
        }
        previous = &output;
    }
}

JointCommand PolicyController::compute(const Vector<4>& state, const Reference& reference) {
    constexpr double kAngle = 0.25;
    constexpr double kRate = 4.0;
    constexpr double kReferenceRate = 6.0;
    constexpr double kReferenceAcceleration = 18.0;
    const Vector<4> error = state - reference.state();
    integral_ =
        (integral_ + period_ * error.head<2>()).cwiseMax(-kIntegralLimit).cwiseMin(kIntegralLimit);
    observation_ << error.head<2>() / kAngle, error.tail<2>() / kRate, std::sin(state(0)),
        std::cos(state(0)), std::sin(state(1)), std::cos(state(1)), reference.rate / kReferenceRate,
        reference.acceleration / kReferenceAcceleration, integral_ / kIntegralLimit, action_;
    evaluate();
    if (!outputs_.back().allFinite()) {
        JointCommand failed;
        failed.mode = network_.mode;
        failed.torque.setConstant(std::numeric_limits<double>::quiet_NaN());
        return failed;
    }
    action_ = outputs_.back().cwiseMax(-1.0).cwiseMin(1.0);
    switch (network_.mode) {
        case ControlMode::Torque:
            return JointCommand::ofTorque(action_.cwiseProduct(limits_.max));
        case ControlMode::Velocity:
            return JointCommand::ofVelocity(reference.rate + kVelocityScale * action_);
        case ControlMode::Position:
            return JointCommand::ofPosition(reference.angle + kPositionScale * action_,
                                            reference.rate);
    }
    return {};
}

}  // namespace pendulum
