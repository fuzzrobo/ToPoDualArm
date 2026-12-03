// SPDX-License-Identifier: Apache-2.0
#include "topoarm_hardware/floor_guard.hpp"
#include "topoarm_hardware/robot_model.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tinyxml2.h>

namespace fuzzrobo::topoarm_hardware {
namespace {
using Eigen::Vector3d;
using Eigen::AngleAxisd;
std::string attribute(const tinyxml2::XMLElement *element, const char *name) {
    const char *value = element ? element->Attribute(name) : nullptr;
    if (!value || !*value)
        throw std::invalid_argument(std::string("URDF属性がありません: ") + name);
    return value;
}
Vector3d vector_attribute(const tinyxml2::XMLElement *element, const char *name, Vector3d fallback) {
    const char *value = element ? element->Attribute(name) : nullptr;
    if (!value)
        return fallback;
    std::istringstream in(value);
    Vector3d result;
    for (int i = 0; i < 3; ++i)
        if (!(in >> result[i]) || !std::isfinite(result[i]))
            throw std::invalid_argument(std::string("URDFベクトルが不正です: ") + name);
    std::string extra;
    if (in >> extra)
        throw std::invalid_argument("URDFベクトルの要素数が不正です");
    return result;
}
double scalar_attribute(const tinyxml2::XMLElement *element, const char *name, double fallback) {
    if (!element->Attribute(name))
        return fallback;
    double value;
    if (element->QueryDoubleAttribute(name, &value) != tinyxml2::XML_SUCCESS || !std::isfinite(value))
        throw std::invalid_argument(std::string("URDF数値が不正です: ") + name);
    return value;
}
Eigen::Isometry3d origin_transform(const tinyxml2::XMLElement *origin) {
    Eigen::Isometry3d frame = Eigen::Isometry3d::Identity();
    const auto rpy = vector_attribute(origin, "rpy", {0, 0, 0});
    frame.translation() = vector_attribute(origin, "xyz", Vector3d::Zero());
    frame.linear() = (AngleAxisd(rpy[2], Vector3d::UnitZ()) *
                      AngleAxisd(rpy[1], Vector3d::UnitY()) *
                      AngleAxisd(rpy[0], Vector3d::UnitX())).toRotationMatrix();
    return frame;
}
} // namespace
FloorGuard::FloorGuard(const std::string &path, double floor_z, double margin,
                       const std::string &fragment)
    : floor_(floor_z), margin_(margin) {
    if (!std::isfinite(floor_) || !std::isfinite(margin_) || margin_ < .001)
        throw std::invalid_argument("床高さ・余裕が不正です");
    tinyxml2::XMLDocument document;
    load_robot_urdf(document, path, fragment);
    const auto *root = document.FirstChildElement("robot");
    // 入出力順は関節名で固定し、URDFのXML記述順には依存しない。
    for (const auto &side : {"R_", "L_"}) {
        for (int i = 1; i <= 7; ++i)
            names_.push_back(std::string(side) + "joint" + std::to_string(i));
        names_.push_back(std::string(side) + "gripper_joint");
    }
    std::set<std::string> links, joint_names, independent;
    std::map<std::string, const tinyxml2::XMLElement *> link_elements;
    std::map<std::string, const tinyxml2::XMLElement *> parents;
    std::map<std::string, std::vector<std::string>> children;
    for (auto *link = root->FirstChildElement("link"); link; link = link->NextSiblingElement("link")) {
        const auto name = attribute(link, "name");
        if (!links.insert(name).second)
            throw std::invalid_argument("URDFのlink名が重複しています");
        link_elements.emplace(name, link);
    }
    for (auto *joint = root->FirstChildElement("joint"); joint; joint = joint->NextSiblingElement("joint")) {
        const auto name = attribute(joint, "name"), type = attribute(joint, "type");
        const auto parent = attribute(joint->FirstChildElement("parent"), "link");
        const auto child = attribute(joint->FirstChildElement("child"), "link");
        if (!joint_names.insert(name).second || !links.count(parent) || !links.count(child) ||
            !parents.emplace(child, joint).second)
            throw std::invalid_argument("URDFの関節木が不正です: " + name);
        if (type != "fixed" && type != "revolute" && type != "continuous")
            throw std::invalid_argument("未対応のURDF関節種別です: " + type);
        if (type != "fixed" && !joint->FirstChildElement("mimic"))
            independent.insert(name);
        children[parent].push_back(child);
    }
    const bool pan = independent.count("neck_pan_joint");
    const bool tilt = independent.count("neck_tilt_joint");
    if (pan != tilt)
        throw std::invalid_argument("URDFのパンチルトには両軸が必要です");
    if (pan)
        names_.insert(names_.end(), {"neck_pan_joint", "neck_tilt_joint"});
    if (independent != std::set<std::string>(names_.begin(), names_.end()))
        throw std::invalid_argument("URDFには両腕・指の16関節、またはパンチルト付きの18関節が必要です");
    std::map<std::string, int> indices;
    for (size_t i = 0; i < names_.size(); ++i)
        indices[names_[i]] = int(i);
    std::vector<std::string> roots;
    for (const auto &link : links)
        if (!parents.count(link))
            roots.push_back(link);
    if (roots.size() != 1)
        throw std::invalid_argument("URDFのroot linkが一意ではありません");
    std::map<std::string, int> body_indices;
    struct Body { int parent; Step step; };
    std::vector<Body> bodies;
    std::function<void(const std::string &, int)> append = [&](const std::string &name, int parent) {
        if (body_indices.count(name))
            throw std::invalid_argument("URDFの関節木に循環があります");
        Step step;
        if (parents.count(name)) {
            const auto *joint = parents.at(name);
            step.origin = origin_transform(joint->FirstChildElement("origin"));
            if (attribute(joint, "type") != "fixed") {
                step.axis = vector_attribute(joint->FirstChildElement("axis"), "xyz", Vector3d::UnitX());
                const double norm = step.axis.norm();
                if (!std::isfinite(norm) || norm < 1e-12)
                    throw std::invalid_argument("URDFの回転軸が不正です");
                step.axis /= norm;
                std::string source = attribute(joint, "name");
                if (const auto *mimic = joint->FirstChildElement("mimic")) {
                    source = attribute(mimic, "joint");
                    step.scale = scalar_attribute(mimic, "multiplier", 1);
                    step.offset = scalar_attribute(mimic, "offset", 0);
                }
                if (!indices.count(source) || step.scale == 0)
                    throw std::invalid_argument("URDFのmimic参照が不正です: " + source);
                step.joint = indices.at(source);
            }
        }
        const int index = int(bodies.size());
        body_indices[name] = index;
        bodies.push_back({parent, step});
        for (const auto &child : children[name])
            append(child, index);
    };
    append(roots.front(), -1);
    if (body_indices.size() != links.size())
        throw std::invalid_argument("URDFに到達不能なlinkがあります");
    std::set<size_t> used;
    for (int side = 0; side < 2; ++side) {
        const std::string tcp = side == 0 ? "R_tcp" : "L_tcp";
        if (!body_indices.count(tcp))
            throw std::invalid_argument("URDFに手先基準点がありません: " + tcp);
        std::vector<int> path;
        for (int i = body_indices.at(tcp); i >= 0; i = bodies[i].parent) {
            path.push_back(i);
            if (bodies[i].step.joint < 0)
                continue;
            const auto index = size_t(bodies[i].step.joint);
            if (!used.insert(index).second)
                throw std::invalid_argument("左右TCPの共通可動関節・連動経路は未対応です");
            groups_[side].push_back(index);
        }
        if (groups_[side].empty())
            throw std::invalid_argument("TCPに可動関節がありません");
        // 固定リンクを畳み込み、実行時にはTCP経路の可動関節だけを評価する。
        Eigen::Isometry3d fixed = Eigen::Isometry3d::Identity();
        for (auto it = path.rbegin(); it != path.rend(); ++it) {
            auto step = bodies[*it].step;
            fixed = fixed * step.origin;
            if (step.joint >= 0) {
                step.origin = fixed;
                chains_[side].push_back(step);
                fixed.setIdentity();
            }
        }
        tips_[side] = fixed;
        if (chains_[side].size() != 7)
            throw std::invalid_argument("TCPには腕の7関節が必要です");
        const auto prefix = tcp.substr(0, 2);
        const int gripper = indices.at(prefix + "gripper_joint");
        groups_[side].push_back(gripper);
        for (size_t finger = 0; finger < pads_[side].size(); ++finger) {
            const auto name = prefix + (finger == 0 ? "finger_left" : "finger_right");
            if (!link_elements.count(name))
                throw std::invalid_argument("URDFに指リンクがありません: " + name);
            const auto &body = bodies.at(body_indices.at(name));
            const auto &tip = bodies.at(body_indices.at(tcp));
            if (body.parent != tip.parent || body.step.joint != gripper || tip.step.joint >= 0)
                throw std::invalid_argument("TCPと指の関節構成が不正です: " + name);
            const auto pad_name = name + "_pad";
            const auto *collision = link_elements.at(name)->FirstChildElement("collision");
            for (; collision; collision = collision->NextSiblingElement("collision")) {
                if (collision->Attribute("name", pad_name.c_str()))
                    break;
            }
            const auto *geometry = collision ? collision->FirstChildElement("geometry") : nullptr;
            const auto *box = geometry ? geometry->FirstChildElement("box") : nullptr;
            auto &pad = pads_[side][finger];
            pad.half_size = vector_attribute(box, "size", Vector3d::Zero()) / 2;
            if ((pad.half_size.array() <= 0).any())
                throw std::invalid_argument("URDFに指先パッドのboxがありません: " + name);
            pad.finger = body.step;
            pad.finger.origin = tip.step.origin.inverse() * body.step.origin;
            pad.box = origin_transform(collision->FirstChildElement("origin"));
        }
    }
}
void FloorGuard::validate(const std::vector<double> &q) const {
    if (q.size() != names_.size())
        throw std::invalid_argument("床補正の軸数が不一致です");
    for (double v : q)
        if (!std::isfinite(v))
            throw std::invalid_argument("床補正の角度が非有限です");
}
Eigen::Isometry3d FloorGuard::tcp(const std::vector<double> &q, int side) const {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    for (const auto &step : chains_[side]) {
        pose = pose * step.origin;
        pose.rotate(AngleAxisd(q[step.joint] * step.scale + step.offset, step.axis));
    }
    return pose * tips_[side];
}
double FloorGuard::distance(const std::vector<double> &q, int side) const {
    const auto end = tcp(q, side);
    auto d = std::numeric_limits<double>::infinity();
    for (const auto &pad : pads_[side]) {
        const auto &finger = pad.finger;
        Eigen::Isometry3d pose = end * finger.origin;
        pose.rotate(AngleAxisd(q[finger.joint] * finger.scale + finger.offset, finger.axis));
        pose = pose * pad.box;
        const double extent = pose.linear().row(2).cwiseAbs().dot(pad.half_size);
        d = std::min(d, pose.translation().z() - extent - floor_);
    }
    if (!std::isfinite(d))
        throw std::runtime_error("床距離を計算できません");
    return d;
}
std::array<double, 2> FloorGuard::clearance(const std::vector<double> &q) const {
    validate(q);
    return {distance(q, 0), distance(q, 1)};
}
double FloorGuard::clip_side(const std::vector<double> &current, const std::vector<double> &target,
                             int side, std::vector<double> &positions, int &evaluations) const {
    constexpr double step = .25 * 3.14159265358979323846 / 180;
    auto q = current;
    double span = 0;
    for (size_t j : groups_[side])
        span = std::max(span, std::abs(target[j] - current[j]));
    double threshold = std::min(distance(current, side), margin_ + .002);
    ++evaluations;
    const int count = std::max(1, int(std::ceil(span / step)));
    if (count > 10000)
        throw std::invalid_argument("床補正の入力角度が過大です");
    auto evaluate = [&](double t) {
        for (size_t j : groups_[side])
            q[j] = current[j] + t * (target[j] - current[j]);
        ++evaluations;
        return distance(q, side);
    };

    double fraction = 0;
    for (int k = 1; k <= count; ++k) {
        const double t = double(k) / count, d = evaluate(t);
        if (d + 1e-10 < threshold) {
            double hi = t;
            for (int n = 0; n < 16; ++n) {
                const double mid = (fraction + hi) / 2;
                if (evaluate(mid) + 1e-10 >= threshold)
                    fraction = mid;
                else
                    hi = mid;
            }
            break;
        }
        fraction = t;
        // 余裕内から退避中は、途中で再び床に近づく指令を受け付けない。
        threshold = std::min(margin_ + .002, std::max(threshold, d));
    }
    for (size_t j : groups_[side])
        positions[j] = current[j] + fraction * (target[j] - current[j]);
    return fraction;
}
FloorGuard::Result FloorGuard::clip(const std::vector<double> &current,
                                    const std::vector<double> &target) const {
    validate(current);
    validate(target);
    Result result;
    result.positions = target;
    result.before = clearance(target);
    const auto initial = clearance(current);
    result.evaluations = 4;
    for (int side = 0; side < 2; ++side) {
        result.recovering[side] = initial[side] < margin_ + .002;
        result.fraction[side] = clip_side(current, target, side, result.positions, result.evaluations);
    }
    result.after = clearance(result.positions);
    result.evaluations += 2;
    return result;
}
FloorGuard::Result FloorGuard::track(const std::vector<double> &measured,
                                     const std::vector<double> &previous_goal,
                                     const std::vector<double> &target) const {
    // 補正の起点は最後に送信できた目標。荷重で動く実測値を保持目標に取り込まない。
    validate(measured);
    validate(previous_goal);
    validate(target);
    auto result = clip(previous_goal, target);
    for (int side = 0; side < 2; ++side) {
        if (result.fraction[side] >= 1.)
            continue;
        const auto origin = tcp(previous_goal, side);
        const Eigen::Vector3d goal = tcp(target, side).translation();
        Eigen::Vector3d translation = goal - origin.translation();
        translation.z() = std::max(0., translation.z());
        if (translation.norm() < .0001)
            continue;

        // 手首を回してパッドが床に入る場合は、姿勢を保つようにして横・上への移動を試す。
        // TCPは移動方向の評価だけに使い、床との距離は常にパッドの箱で判定する。
        constexpr double epsilon = 1e-6;
        Eigen::Matrix<double, 6, 7> jacobian;
        auto alternative = previous_goal;
        for (size_t i = 0; i < chains_[side].size(); ++i) {
            const auto joint = chains_[side][i].joint;
            alternative[joint] += epsilon;
            const auto shifted = tcp(alternative, side);
            jacobian.col(i).head<3>() = (shifted.translation() - origin.translation()) / epsilon;
            const AngleAxisd turn(shifted.linear() * origin.linear().transpose());
            jacobian.col(i).tail<3>() = (.12 / epsilon * turn.angle()) * turn.axis();
            alternative[joint] = previous_goal[joint];
        }
        const Eigen::Matrix<double, 7, 7> normal =
            jacobian.transpose() * jacobian + .0025 * Eigen::Matrix<double, 7, 7>::Identity();
        const Eigen::Matrix<double, 7, 1> step =
            normal.ldlt().solve(jacobian.topRows<3>().transpose() * translation);
        for (size_t i = 0; i < chains_[side].size(); ++i) {
            const auto joint = chains_[side][i].joint;
            alternative[joint] += std::clamp(step[i], std::min(0., target[joint] - previous_goal[joint]),
                                                      std::max(0., target[joint] - previous_goal[joint]));
        }

        // 可動域と一周期の変位を広げず、実測と前回指令の両方から通れる経路だけ採用する。
        auto candidate = result.positions;
        const auto fraction = clip_side(previous_goal, alternative, side, candidate, result.evaluations);
        if (fraction > 1e-7 &&
            (goal - tcp(candidate, side).translation()).norm() + .00005 <
                (goal - tcp(result.positions, side).translation()).norm() &&
            clip_side(measured, candidate, side, alternative, result.evaluations) >= 1 - 1e-7) {
            for (size_t joint : groups_[side])
                result.positions[joint] = candidate[joint];
            // fractionは元の指令に対する補正の有無を示す。保持判定は実際の経路で行う。
        }
    }
    auto reachable = clip(measured, result.positions);
    result.evaluations += reachable.evaluations;
    for (int side = 0; side < 2; ++side) {
        result.recovering[side] = reachable.recovering[side];
        const bool moved = std::any_of(groups_[side].begin(), groups_[side].end(), [&](size_t j) {
            return std::abs(result.positions[j] - previous_goal[j]) > 1e-9;
        });
        if ((!moved && result.fraction[side] < 1e-7) || reachable.fraction[side] < 1 - 1e-7) {
            result.holding[side] = true;
            result.fraction[side] = 0;
            for (size_t j : groups_[side])
                result.positions[j] = previous_goal[j];
        }
    }
    result.after = clearance(result.positions);
    result.evaluations += 2;
    return result;
}

} // namespace fuzzrobo::topoarm_hardware
