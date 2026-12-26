#include "urdf.h"

#include <map>
#include <sstream>

#include <tinyxml2.h>

using tinyxml2::XMLElement;

namespace {

Vec3 readVec3(const XMLElement* element, const char* attribute, Vec3 fallback) {
    const char* text = element ? element->Attribute(attribute) : nullptr;
    if (!text) return fallback;
    Vec3 value = fallback;
    std::istringstream in(text);
    in >> value.x >> value.y >> value.z;
    return value;
}

Mat4 readOrigin(const XMLElement& element) {
    const XMLElement* origin = element.FirstChildElement("origin");
    Vec3 xyz = readVec3(origin, "xyz", {0, 0, 0});
    Vec3 rpy = readVec3(origin, "rpy", {0, 0, 0});
    return translation(xyz) * rotationFromRpy(rpy.x, rpy.y, rpy.z);
}

std::string directoryOf(const std::string& path) {
    size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? "" : path.substr(0, slash + 1);
}

std::string attributeOrEmpty(const XMLElement& element, const char* name) {
    const char* value = element.Attribute(name);
    return value ? value : "";
}

bool readVisual(const XMLElement& element, const std::string& folder, Visual& visual) {
    const XMLElement* geometry = element.FirstChildElement("geometry");
    const XMLElement* mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
    if (!mesh || !mesh->Attribute("filename")) return false;
    const std::string file = mesh->Attribute("filename");
    visual.meshPath = file[0] == '/' ? file : folder + file;
    visual.linkFromMesh = readOrigin(element) * scaling(readVec3(mesh, "scale", {1, 1, 1}));
    if (const XMLElement* material = element.FirstChildElement("material")) {
        visual.material = attributeOrEmpty(*material, "name");
    }
    return true;
}

physics::Mass readMass(const XMLElement& link) {
    const XMLElement* inertial = link.FirstChildElement("inertial");
    const XMLElement* mass = inertial ? inertial->FirstChildElement("mass") : nullptr;
    const XMLElement* inertia = inertial ? inertial->FirstChildElement("inertia") : nullptr;
    if (!mass || !inertia) return {};
    const auto about = [&](const char* name) { return inertia->DoubleAttribute(name, 0); };
    const double xy = about("ixy"), xz = about("ixz"), yz = about("iyz");
    const physics::Mass own{mass->DoubleAttribute("value", 0), {},
                            {{about("ixx"), xy, xz}, {xy, about("iyy"), yz}, {xz, yz, about("izz")}}};
    return physics::movedBy(own, physics::poseOf(readOrigin(*inertial)));
}

bool readLinks(const XMLElement& root, const std::string& folder, std::vector<Link>& links,
               std::map<std::string, int>& linkIndex, std::string& error) {
    for (const XMLElement* l = root.FirstChildElement("link"); l; l = l->NextSiblingElement("link")) {
        Link link;
        link.name = attributeOrEmpty(*l, "name");
        if (link.name.empty() || linkIndex.count(link.name)) {
            error = "a link has no name, or two links share the name '" + link.name + "'";
            return false;
        }
        for (const XMLElement* v = l->FirstChildElement("visual"); v; v = v->NextSiblingElement("visual")) {
            Visual visual;
            if (readVisual(*v, folder, visual)) link.visuals.push_back(visual);
        }
        link.mass = readMass(*l);
        linkIndex[link.name] = static_cast<int>(links.size());
        links.push_back(link);
    }
    return true;
}

bool readJoint(const XMLElement& element, const std::map<std::string, int>& linkIndex, Joint& joint,
               std::string& error) {
    const std::map<std::string, JointType> kTypes = {
        {"revolute", JointType::Revolute},
        {"continuous", JointType::Revolute},
        {"prismatic", JointType::Prismatic},
        {"fixed", JointType::Fixed},
    };
    joint.name = attributeOrEmpty(element, "name");
    const std::string typeName = attributeOrEmpty(element, "type");
    const auto type = kTypes.find(typeName);
    if (type == kTypes.end()) {
        error = "joint '" + joint.name + "' has unsupported type '" + typeName + "'";
        return false;
    }
    joint.type = type->second;

    const XMLElement* parentElement = element.FirstChildElement("parent");
    const XMLElement* childElement = element.FirstChildElement("child");
    const auto parent = linkIndex.find(parentElement ? attributeOrEmpty(*parentElement, "link") : "");
    const auto child = linkIndex.find(childElement ? attributeOrEmpty(*childElement, "link") : "");
    if (parent == linkIndex.end() || child == linkIndex.end()) {
        error = "joint '" + joint.name + "' does not name two existing links";
        return false;
    }
    joint.parent = parent->second;
    joint.child = child->second;

    joint.origin = readOrigin(element);
    joint.axis = readVec3(element.FirstChildElement("axis"), "xyz", {1, 0, 0});
    if (const XMLElement* limit = element.FirstChildElement("limit")) {
        joint.lower = limit->DoubleAttribute("lower", 0);
        joint.upper = limit->DoubleAttribute("upper", 0);
    }
    return true;
}

bool readJoints(const XMLElement& root, const std::vector<Link>& links, const std::map<std::string, int>& linkIndex,
                std::vector<Joint>& joints, std::vector<bool>& hasParent, std::string& error) {
    hasParent.assign(links.size(), false);
    for (const XMLElement* j = root.FirstChildElement("joint"); j; j = j->NextSiblingElement("joint")) {
        Joint joint;
        if (!readJoint(*j, linkIndex, joint, error)) return false;
        if (hasParent[joint.child]) {
            error = "link '" + links[joint.child].name + "' is the child of two joints";
            return false;
        }
        hasParent[joint.child] = true;
        joints.push_back(joint);
    }
    return true;
}

bool findRoot(const std::vector<bool>& hasParent, Robot& robot, std::string& error) {
    for (size_t i = 0; i < robot.links.size(); ++i) {
        if (hasParent[i]) continue;
        if (robot.root != -1) {
            error = "links '" + robot.links[robot.root].name + "' and '" + robot.links[i].name +
                    "' are both roots; a robot needs exactly one";
            return false;
        }
        robot.root = static_cast<int>(i);
    }
    if (robot.root == -1) {
        error = "the joints form a loop: no link is a root";
        return false;
    }
    return true;
}

std::vector<Joint> parentsBeforeChildren(const std::vector<Joint>& joints, int root) {
    std::vector<Joint> ordered;
    std::vector<int> reached = {root};
    for (size_t next = 0; next < reached.size(); ++next) {
        for (const Joint& joint : joints) {
            if (joint.parent != reached[next]) continue;
            ordered.push_back(joint);
            reached.push_back(joint.child);
        }
    }
    return ordered;
}

}

int Robot::findJoint(const std::string& jointName) const {
    for (size_t i = 0; i < joints.size(); ++i) {
        if (joints[i].name == jointName) return static_cast<int>(i);
    }
    return -1;
}

bool loadUrdf(const std::string& path, Robot& robot, std::string& error) {
    tinyxml2::XMLDocument document;
    if (document.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) {
        error = "cannot read " + path + ": " + document.ErrorStr();
        return false;
    }
    const XMLElement* root = document.FirstChildElement("robot");
    if (!root) {
        error = path + " has no <robot> element";
        return false;
    }
    robot = Robot();
    robot.name = attributeOrEmpty(*root, "name");

    std::map<std::string, int> linkIndex;
    if (!readLinks(*root, directoryOf(path), robot.links, linkIndex, error)) return false;
    if (robot.links.empty()) {
        error = path + " has no links";
        return false;
    }

    std::vector<Joint> joints;
    std::vector<bool> hasParent;
    if (!readJoints(*root, robot.links, linkIndex, joints, hasParent, error)) return false;
    if (!findRoot(hasParent, robot, error)) return false;
    robot.joints = parentsBeforeChildren(joints, robot.root);
    if (robot.joints.size() != joints.size()) {
        error = "some joints are not connected to the root link '" + robot.links[robot.root].name + "'";
        return false;
    }
    return true;
}
