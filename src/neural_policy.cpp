#include "pendulum/neural_policy.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <numeric>
#include <random>
#include <stdexcept>

#include "validation.hpp"

namespace pendulum {
namespace {

using Weights = NeuralPolicy::Weights;
using Batch = Eigen::MatrixXd;

constexpr const char* kFormat = "pendulum-tracking-policy-8-32-32-2";

/// Makes the errors that occur while tracking about one unit large and adds the pose.
Vector<NeuralPolicy::kFeatures> features(const Vector<4>& error, const Vector<2>& pose) {
    constexpr double kAngle = 0.25;  // [rad]
    constexpr double kRate = 4.0;    // [rad/s]
    Vector<NeuralPolicy::kFeatures> result;
    result << error.head<2>() / kAngle, error.tail<2>() / kRate, std::sin(pose(0)),
        std::cos(pose(0)), std::sin(pose(1)), std::cos(pose(1));
    return result;
}

/// The same pose with the opposite error.
template <typename Derived>
auto mirrored(const Eigen::MatrixBase<Derived>& inputs) {
    typename Derived::PlainObject result = inputs;
    result.template topRows<4>() *= -1.0;
    return result;
}

/// Calls a function on each weight matrix, for one or several sets of weights at once.
template <typename Function, typename... Sets>
void forEachLayer(Function function, Sets&... sets) {
    function(sets.input...);
    function(sets.input_bias...);
    function(sets.hidden...);
    function(sets.hidden_bias...);
    function(sets.output...);
}

/// Hidden and output activations for a batch, one example per column.
struct Activations {
    Batch first, second, output;
};

Activations forward(const Weights& w, const Batch& inputs) {
    Activations a;
    a.first = ((w.input * inputs).colwise() + w.input_bias).array().tanh().matrix();
    a.second = ((w.hidden * a.first).colwise() + w.hidden_bias).array().tanh().matrix();
    a.output = (w.output * a.second).array().tanh().matrix();
    return a;
}

/// Adds the gradient of the loss, given its slope with respect to each output.
void backward(const Weights& w, const Batch& inputs, const Activations& a, const Batch& slope,
              Weights& gradient) {
    const Batch d_output = slope.array() * (1.0 - a.output.array().square());
    const Batch d_second =
        (w.output.transpose() * d_output).array() * (1.0 - a.second.array().square());
    const Batch d_first =
        (w.hidden.transpose() * d_second).array() * (1.0 - a.first.array().square());
    gradient.output += d_output * a.second.transpose();
    gradient.hidden += d_second * a.first.transpose();
    gradient.hidden_bias += d_second.rowwise().sum();
    gradient.input += d_first * inputs.transpose();
    gradient.input_bias += d_first.rowwise().sum();
}

Weights randomWeights(std::mt19937_64& generator) {
    Weights w;
    const auto fill = [&generator](auto& matrix) {
        const double spread = std::sqrt(2.0 / static_cast<double>(matrix.rows() + matrix.cols()));
        std::normal_distribution<double> normal(0.0, spread);
        matrix = matrix.unaryExpr([&](double) { return normal(generator); }).eval();
    };
    fill(w.input);
    fill(w.input_bias);
    fill(w.hidden);
    fill(w.hidden_bias);
    fill(w.output);
    return w;
}

template <typename Derived>
nlohmann::json toJson(const Eigen::MatrixBase<Derived>& matrix) {
    auto rows = nlohmann::json::array();
    for (Eigen::Index r = 0; r < matrix.rows(); ++r) {
        auto row = nlohmann::json::array();
        for (Eigen::Index c = 0; c < matrix.cols(); ++c) {
            row.push_back(matrix(r, c));
        }
        rows.push_back(row);
    }
    return rows;
}

template <typename Derived>
void fromJson(const nlohmann::json& json, Eigen::MatrixBase<Derived>& matrix) {
    if (json.size() != static_cast<std::size_t>(matrix.rows())) {
        throw std::runtime_error("wrong layer size");
    }
    for (Eigen::Index r = 0; r < matrix.rows(); ++r) {
        const auto& row = json.at(static_cast<std::size_t>(r));
        if (row.size() != static_cast<std::size_t>(matrix.cols())) {
            throw std::runtime_error("wrong layer size");
        }
        for (Eigen::Index c = 0; c < matrix.cols(); ++c) {
            matrix(r, c) = row.at(static_cast<std::size_t>(c)).get<double>();
        }
    }
}

}  // namespace

NeuralPolicy::NeuralPolicy(const Weights& weights, const Vector<2>& max_correction)
    : weights_(weights), max_correction_(max_correction) {
    TorqueLimits<2>{max_correction}.validate();
    bool finite = true;
    forEachLayer([&finite](const auto& layer) { finite = finite && layer.allFinite(); }, weights_);
    if (!finite) {
        throw std::invalid_argument("network weights must be finite");
    }
}

Vector<2> NeuralPolicy::evaluate(const Vector<kFeatures>& inputs) const {
    const Vector<kHidden> first =
        (weights_.input * inputs + weights_.input_bias).array().tanh().matrix();
    const Vector<kHidden> second =
        (weights_.hidden * first + weights_.hidden_bias).array().tanh().matrix();
    return (weights_.output * second).array().tanh().matrix();
}

Vector<2> NeuralPolicy::operator()(const Vector<4>& error, const Vector<2>& pose) const {
    const Vector<kFeatures> inputs = features(error, pose);
    return 0.5 * max_correction_.cwiseProduct(evaluate(inputs) - evaluate(mirrored(inputs)));
}

NeuralPolicy NeuralPolicy::load(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open policy file " + path);
    }
    try {
        const nlohmann::json json = nlohmann::json::parse(file);
        if (json.at("format").get<std::string>() != kFormat) {
            throw std::runtime_error("unknown format");
        }
        Weights w;
        fromJson(json.at("input"), w.input);
        fromJson(json.at("input_bias"), w.input_bias);
        fromJson(json.at("hidden"), w.hidden);
        fromJson(json.at("hidden_bias"), w.hidden_bias);
        fromJson(json.at("output"), w.output);
        Vector<2> max_correction;
        fromJson(json.at("max_correction"), max_correction);
        return {w, max_correction};
    } catch (const std::exception& error) {
        throw std::runtime_error("policy file " + path + ": " + error.what());
    }
}

void NeuralPolicy::save(const std::string& path) const {
    const nlohmann::json json = {{"note", "Written by train_policy. Do not edit by hand."},
                                 {"format", kFormat},
                                 {"max_correction", toJson(max_correction_)},
                                 {"input", toJson(weights_.input)},
                                 {"input_bias", toJson(weights_.input_bias)},
                                 {"hidden", toJson(weights_.hidden)},
                                 {"hidden_bias", toJson(weights_.hidden_bias)},
                                 {"output", toJson(weights_.output)}};
    std::ofstream file(path);
    file << json.dump() << '\n';
    file.close();
    if (!file) {
        throw std::runtime_error("could not write " + path);
    }
}

NeuralPolicy trainPolicy(const std::vector<PolicyExample>& examples,
                         const Vector<2>& max_correction, const TrainingOptions& options,
                         const NeuralPolicy::Weights* start) {
    TorqueLimits<2>{max_correction}.validate();
    detail::requirePositive(options.learning_rate, "learning_rate");
    if (examples.empty() || options.epochs < 1 || options.batch < 1) {
        throw std::invalid_argument("training needs examples, epochs and a batch size");
    }
    constexpr double kMomentum = 0.9;
    constexpr double kVarianceDecay = 0.999;
    constexpr double kEpsilon = 1e-8;

    std::mt19937_64 generator(options.seed);
    Weights weights = start != nullptr ? *start : randomWeights(generator);
    Weights mean;
    Weights variance;
    double mean_correction = 1.0;
    double variance_correction = 1.0;

    std::vector<std::size_t> order(examples.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    for (int epoch = 0; epoch < options.epochs; ++epoch) {
        std::shuffle(order.begin(), order.end(), generator);
        const double progress = static_cast<double>(epoch) / options.epochs;
        const double rate = options.learning_rate * std::pow(0.1, progress);
        for (std::size_t first = 0; first < order.size();
             first += static_cast<std::size_t>(options.batch)) {
            const auto count = static_cast<Eigen::Index>(
                std::min(order.size() - first, static_cast<std::size_t>(options.batch)));
            Batch inputs(NeuralPolicy::kFeatures, count);
            Batch wanted(NeuralPolicy::kOutputs, count);
            for (Eigen::Index i = 0; i < count; ++i) {
                const PolicyExample& example = examples[order[first + static_cast<std::size_t>(i)]];
                inputs.col(i) = features(example.error, example.pose);
                wanted.col(i) = example.correction.cwiseQuotient(max_correction);
            }

            // The output is half the difference of the network at an error and at its opposite.
            const Batch opposite = mirrored(inputs);
            const Activations plus = forward(weights, inputs);
            const Activations minus = forward(weights, opposite);
            const Batch slope =
                (0.5 * (plus.output - minus.output) - wanted) / static_cast<double>(count);
            Weights gradient;
            backward(weights, inputs, plus, slope, gradient);
            backward(weights, opposite, minus, -slope, gradient);

            mean_correction *= kMomentum;
            variance_correction *= kVarianceDecay;
            forEachLayer(
                [&](auto& w, auto& m, auto& v, const auto& g) {
                    m = kMomentum * m + (1.0 - kMomentum) * g;
                    v = kVarianceDecay * v + (1.0 - kVarianceDecay) * g.cwiseAbs2();
                    w.array() -= rate * (m.array() / (1.0 - mean_correction)) /
                                 ((v.array() / (1.0 - variance_correction)).sqrt() + kEpsilon);
                },
                weights, mean, variance, gradient);
        }
    }
    return {weights, max_correction};
}

Vector<2> policyError(const NeuralPolicy& policy, const std::vector<PolicyExample>& examples) {
    Vector<2> sum = Vector<2>::Zero();
    for (const PolicyExample& example : examples) {
        sum += (policy(example.error, example.pose) - example.correction).cwiseAbs2();
    }
    return (sum / static_cast<double>(std::max<std::size_t>(examples.size(), 1))).cwiseSqrt();
}

}  // namespace pendulum
