/*
 * URDF Self-Collision and Environment Collision Detection Demo
 * 
 * 这个demo展示如何：
 * 1. 解析URDF文件
 * 2. 使用RBDL计算正向运动学（给定关节角度）
 * 3. 使用FCL检测机器人自碰撞（相邻关节不做碰撞检测）
 * 4. 加载点云数据并检测机器人与环境的碰撞
 */

#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>
#include <map>
#include <set>
#include <cmath>
#include <limits>
#include <memory>
#include <filesystem>
#include <cstring>
#include <algorithm>
#include <cctype>
#include <tuple>
#include <cstdint>
#include <thread>
#include <chrono>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include <urdf/model.h>
#include <urdf/link.h>
#include <urdf/joint.h>
#include <urdf/geometry.h>

#include <rbdl/rbdl.h>
#include <rbdl/rbdl_utils.h>
#include <rbdl/Kinematics.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <fcl/fcl.h>
#include <fcl/geometry/bvh/BVH_model.h>
#include <fcl/narrowphase/collision.h>
#include <fcl/narrowphase/collision_object.h>
#include <fcl/geometry/shape/box.h>
#include <fcl/geometry/shape/sphere.h>
#include <fcl/geometry/shape/cylinder.h>
#include <fcl/geometry/shape/capsule.h>

// 尝试包含八叉树支持（如果FCL编译时启用了octomap）
#ifdef FCL_HAVE_OCTOMAP
#include <fcl/geometry/octree/octree.h>
#include <octomap/octomap.h>
#endif

#ifdef ENABLE_VISUALIZATION
#include <GL/gl.h>
#include <GL/glu.h>
#ifdef __APPLE__
#include <GLUT/glut.h>
#else
#include <GL/glut.h>
#endif
#endif

using namespace RigidBodyDynamics;
using namespace RigidBodyDynamics::Math;
// 不使用 using namespace fcl; 以避免 Vector3d 等类型冲突

namespace {

/**
 * 读取文件内容到字符串
 */
std::string ReadFileToString(const std::string& path) {
  std::ifstream file(path);
  if (!file.is_open()) {
    throw std::runtime_error("无法打开文件: " + path);
  }
  std::ostringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

/**
 * 将URDF关节类型转换为RBDL关节
 */
Joint GetRBDLJoint(const std::shared_ptr<urdf::Joint>& urdf_joint) {
  Joint rbdl_joint;
  
  if (urdf_joint->type == urdf::JointType::REVOLUTE ||
      urdf_joint->type == urdf::JointType::CONTINUOUS) {
    rbdl_joint = Joint(SpatialVector(urdf_joint->axis.x, urdf_joint->axis.y,
                                     urdf_joint->axis.z, 0., 0., 0.));
  } else if (urdf_joint->type == urdf::JointType::PRISMATIC) {
    rbdl_joint = Joint(SpatialVector(0., 0., 0., urdf_joint->axis.x,
                                     urdf_joint->axis.y, urdf_joint->axis.z));
  } else if (urdf_joint->type == urdf::JointType::FIXED) {
    rbdl_joint = Joint(JointTypeFixed);
  } else {
    std::ostringstream error_msg;
    error_msg << "不支持的关节类型: " << urdf_joint->type 
              << " (关节名称: " << urdf_joint->name << ")";
    throw std::runtime_error(error_msg.str());
  }
  
  return rbdl_joint;
}

/**
 * 从URDF链接创建RBDL Body
 */
Body GetRBDLBody(const std::shared_ptr<urdf::Link>& urdf_link, bool is_root_link) {
  Vector3d link_inertial_position = Vector3d::Zero();
  Vector3d link_inertial_rpy = Vector3d::Zero();
  Matrix3d link_inertial_inertia = Matrix3d::Zero();
  double link_inertial_mass = 0.;
  
  if (urdf_link->inertial.has_value()) {
    const auto& I = urdf_link->inertial.value();
    link_inertial_mass = I.mass;
    
    link_inertial_position.set(
      I.origin.position.x,
      I.origin.position.y,
      I.origin.position.z);
    
    if (!is_root_link) {
      double roll, pitch, yaw;
      I.origin.rotation.getRpy(roll, pitch, yaw);
      link_inertial_rpy.set(roll, pitch, yaw);
      
      if (roll != 0 || pitch != 0 || yaw != 0) {
        std::ostringstream error_msg;
        error_msg << "错误: 链接 '" << urdf_link->name
                  << "' 的惯性坐标系有旋转，RBDL不支持。";
        throw std::runtime_error(error_msg.str());
      }
    }
    
    link_inertial_inertia(0, 0) = I.ixx;
    link_inertial_inertia(0, 1) = I.ixy;
    link_inertial_inertia(0, 2) = I.ixz;
    link_inertial_inertia(1, 0) = I.ixy;
    link_inertial_inertia(1, 1) = I.iyy;
    link_inertial_inertia(1, 2) = I.iyz;
    link_inertial_inertia(2, 0) = I.ixz;
    link_inertial_inertia(2, 1) = I.iyz;
    link_inertial_inertia(2, 2) = I.izz;
  }
  
  Body rbdl_body(link_inertial_mass, link_inertial_position,
                 link_inertial_inertia);
  
  return rbdl_body;
}

/**
 * 从URDF变换创建RBDL SpatialTransform
 */
SpatialTransform GetRBDLTransform(const urdf::Transform& urdf_transform) {
  Vector3d translation(
    urdf_transform.position.x,
    urdf_transform.position.y,
    urdf_transform.position.z);
  
  double roll, pitch, yaw;
  urdf_transform.rotation.getRpy(roll, pitch, yaw);
  
  // 理论上urdf的rpy为extrinsic，这里应该左乘才对，但是查阅Rbdl中Xrotx等函数的定义，
  // 发现其定义的旋转矩阵（被动旋转）与通常常见的旋转矩阵（主动旋转）互为转置，故这里用右乘，实际最后得到的仍是子link在父link坐标系下的表示。
  SpatialTransform transform =
    Xrotx(roll) * Xroty(pitch) * Xrotz(yaw) * Xtrans(translation);
  
  return transform;
}

/**
 * 从URDF模型构建RBDL模型
 */
void BuildRBDLModelFromURDF(Model& rbdl_model, 
                           const std::shared_ptr<urdf::UrdfModel>& urdf_model,
                           bool floating_base = false) {
  auto root_link = urdf_model->getRoot();
  if (!root_link) {
    throw std::runtime_error("无法找到URDF根链接");
  }
  
  Body root_body = GetRBDLBody(root_link, true);
  Joint root_joint(JointTypeFixed);
  if (floating_base) {
    root_joint = JointTypeFloatingBase;
  }
  
  rbdl_model.AppendBody(SpatialTransform(), root_joint, root_body, root_link->name);
  
  std::stack<std::shared_ptr<urdf::Link>> link_stack;
  std::stack<int> joint_index_stack;
  
  link_stack.push(root_link);
  joint_index_stack.push(0);
  
  std::vector<std::string> joint_names;
  
  while (!link_stack.empty()) {
    auto cur_link = link_stack.top();
    int joint_idx = joint_index_stack.top();
    
    if (joint_idx < static_cast<int>(cur_link->child_joints.size())) {
      auto cur_joint = cur_link->child_joints[joint_idx];
      
      joint_index_stack.pop();
      joint_index_stack.push(joint_idx + 1);
      
      auto child_link = urdf_model->getLink(cur_joint->child_link_name);
      if (!child_link) {
        std::ostringstream error_msg;
        error_msg << "错误: 找不到子链接 '" << cur_joint->child_link_name << "'";
        throw std::runtime_error(error_msg.str());
      }
      
      link_stack.push(child_link);
      joint_index_stack.push(0);
      
      joint_names.push_back(cur_joint->name);
    } else {
      link_stack.pop();
      joint_index_stack.pop();
    }
  }
  
  for (const auto& joint_name : joint_names) {
    auto urdf_joint = urdf_model->getJoint(joint_name);
    if (!urdf_joint) {
      std::ostringstream error_msg;
      error_msg << "错误: 找不到关节 '" << joint_name << "'";
      throw std::runtime_error(error_msg.str());
    }
    
    auto urdf_parent = urdf_model->getLink(urdf_joint->parent_link_name);
    auto urdf_child = urdf_model->getLink(urdf_joint->child_link_name);
    
    if (!urdf_parent || !urdf_child) {
      std::ostringstream error_msg;
      error_msg << "错误: 找不到关节 '" << joint_name << "' 的父链接或子链接";
      throw std::runtime_error(error_msg.str());
    }
    
    unsigned int parent_id = rbdl_model.GetBodyId(urdf_parent->name.c_str());
    if (parent_id == std::numeric_limits<unsigned int>::max()) {
      std::ostringstream error_msg;
      error_msg << "错误: 找不到父链接 '" << urdf_parent->name 
                << "' 的RBDL ID";
      throw std::runtime_error(error_msg.str());
    }
    
    if (rbdl_model.GetBodyId(urdf_child->name.c_str()) != 
        std::numeric_limits<unsigned int>::max()) {
      continue;
    }
    
    Joint rbdl_joint = GetRBDLJoint(urdf_joint);
    SpatialTransform joint_frame = GetRBDLTransform(urdf_joint->parent_to_joint_transform);
    Body rbdl_body = GetRBDLBody(urdf_child, false);
    
    rbdl_model.AddBody(parent_id, joint_frame, rbdl_joint,
                      rbdl_body, urdf_child->name);
  }
}

/**
 * 解析URDF中的package://路径
 * 将 package://meshes/file.STL 转换为实际文件路径
 */
std::string ResolveURDFMeshPath(const std::string& urdf_path, 
                                 const std::string& mesh_filename) {
  std::string resolved_path = mesh_filename;
  
  // 处理 package:// 路径
  if (mesh_filename.find("package://") == 0) {
    // 移除 package:// 前缀
    std::string relative_path = mesh_filename.substr(10);
    
    // 获取 URDF 文件所在目录
    std::filesystem::path urdf_file_path(urdf_path);
    std::filesystem::path urdf_dir = urdf_file_path.parent_path();
    
    // 组合路径
    resolved_path = (urdf_dir / relative_path).string();
  } else if (mesh_filename.find("://") == std::string::npos) {
    // 相对路径，相对于URDF文件所在目录
    std::filesystem::path urdf_file_path(urdf_path);
    std::filesystem::path urdf_dir = urdf_file_path.parent_path();
    resolved_path = (urdf_dir / mesh_filename).string();
  }
  
  return resolved_path;
}

/**
 * 加载STL文件（支持二进制和ASCII格式）
 */
bool LoadSTLFile(const std::string& filename,
                 std::vector<fcl::Vector3d>& vertices,
                 std::vector<fcl::Triangle>& triangles) {
  vertices.clear();
  triangles.clear();
  
  std::ifstream file(filename, std::ios::binary);
  if (!file.is_open()) {
    std::cerr << "错误: 无法打开STL文件: " << filename << std::endl;
    return false;
  }
  
  // 读取文件开头，检测是否为ASCII格式
  char header[80];
  file.read(header, 80);
  
  // 检查是否包含 "solid" 关键字（ASCII STL的特征）
  bool is_ascii = false;
  std::string header_str(header, 80);
  
  // 移除非打印字符，检查是否为ASCII
  bool all_printable = true;
  for (size_t i = 0; i < 80 && i < header_str.length(); ++i) {
    if (header_str[i] != 0 && !std::isprint(static_cast<unsigned char>(header_str[i]))) {
      all_printable = false;
      break;
    }
  }
  
  if (all_printable) {
    // 转换为小写并检查
    std::string header_lower = header_str;
    std::transform(header_lower.begin(), header_lower.end(), header_lower.begin(), ::tolower);
    if (header_lower.find("solid") == 0) {
      is_ascii = true;
    }
  }
  
  file.close();
  
  if (is_ascii) {
    // ASCII格式（简化实现，实际可能需要更完善的解析）
    std::cerr << "警告: ASCII STL格式暂不完全支持，跳过: " << filename << std::endl;
    return false;
  }
  
  // 二进制格式解析
  file.open(filename, std::ios::binary);
  if (!file.is_open()) {
    return false;
  }
  
  // 跳过80字节头部
  file.seekg(80, std::ios::beg);
  
  // 读取三角形数量
  uint32_t num_triangles = 0;
  file.read(reinterpret_cast<char*>(&num_triangles), sizeof(uint32_t));
  
  // 检查文件大小是否合理
  file.seekg(0, std::ios::end);
  std::streampos file_size = file.tellg();
  std::streampos expected_size = 80 + 4 + num_triangles * 50;
  
  if (num_triangles == 0 || num_triangles > 10000000 || file_size < expected_size) {
    // 可能是ASCII格式或者文件损坏
    std::cerr << "警告: STL文件可能不是二进制格式或已损坏: " << filename 
              << " (三角形数: " << num_triangles << ", 文件大小: " << file_size << ")" << std::endl;
    file.close();
    return false;
  }
  
  // 回到三角形数据开始位置
  file.seekg(84, std::ios::beg);
  
  // 存储顶点索引映射
  std::map<std::tuple<float, float, float>, size_t> vertex_map;
  size_t vertex_count = 0;
  
  // 读取每个三角形
  for (uint32_t i = 0; i < num_triangles; ++i) {
    // 读取法线（12字节，不使用）
    float normal[3];
    file.read(reinterpret_cast<char*>(normal), 12);
    
    // 读取三个顶点
    float v0[3], v1[3], v2[3];
    file.read(reinterpret_cast<char*>(v0), 12);
    file.read(reinterpret_cast<char*>(v1), 12);
    file.read(reinterpret_cast<char*>(v2), 12);
    
    // 跳过属性字节（2字节）
    file.seekg(2, std::ios::cur);
    
    // 添加顶点（去重）
    auto add_vertex = [&](float x, float y, float z) -> size_t {
      // 使用小的容差进行去重
      const float eps = 1e-6f;
      auto key = std::make_tuple(
        std::round(x / eps) * eps,
        std::round(y / eps) * eps,
        std::round(z / eps) * eps
      );
      
      auto it = vertex_map.find(key);
      if (it != vertex_map.end()) {
        return it->second;
      }
      
      size_t idx = vertex_count++;
      vertices.push_back(fcl::Vector3d(x, y, z));
      vertex_map[key] = idx;
      return idx;
    };
    
    size_t idx0 = add_vertex(v0[0], v0[1], v0[2]);
    size_t idx1 = add_vertex(v1[0], v1[1], v1[2]);
    size_t idx2 = add_vertex(v2[0], v2[1], v2[2]);
    
    // 添加三角形
    fcl::Triangle tri;
    tri[0] = idx0;
    tri[1] = idx1;
    tri[2] = idx2;
    triangles.push_back(tri);
  }
  
  file.close();
  
  if (vertices.empty() || triangles.empty()) {
    std::cerr << "警告: STL文件未包含有效的几何数据: " << filename << std::endl;
    return false;
  }  
  return true;
}

/**
 * 从STL文件创建FCL BVH模型
 */
std::shared_ptr<fcl::BVHModel<fcl::OBBRSSd>> CreateBVHModelFromSTL(
    const std::string& filename,
    const urdf::Vector3& scale) {
  std::vector<fcl::Vector3d> vertices;
  std::vector<fcl::Triangle> triangles;
  
  if (!LoadSTLFile(filename, vertices, triangles)) {
    return nullptr;
  }
  
  // 应用scale
  if (scale.x != 1.0 || scale.y != 1.0 || scale.z != 1.0) {
    for (auto& v : vertices) {
      v[0] *= scale.x;
      v[1] *= scale.y;
      v[2] *= scale.z;
    }
  }
  
  // 创建BVH模型
  auto model = std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
  model->beginModel();
  model->addSubModel(vertices, triangles);
  model->endModel();
  
  return model;
}

/**
 * 加载PLY格式点云文件
 */
bool LoadPLYPointCloud(const std::string& filename,
                       std::vector<fcl::Vector3d>& points) {
  points.clear();
  
  std::ifstream file(filename);
  if (!file.is_open()) {
    std::cerr << "错误: 无法打开PLY文件: " << filename << std::endl;
    return false;
  }
  
  std::string line;
  bool in_header = true;
  bool is_binary = false;
  int num_vertices = 0;
  int vertex_count = 0;
  
  // 解析属性类型
  struct Property {
    std::string name;
    std::string type;
  };
  std::vector<Property> vertex_properties;
  bool in_vertex_element = false;
  
  // 读取头部
  while (std::getline(file, line) && in_header) {
    std::istringstream iss(line);
    std::string token;
    iss >> token;
    
    if (token == "format") {
      std::string format_type;
      iss >> format_type;
      if (format_type == "binary_little_endian" || format_type == "binary_big_endian") {
        is_binary = true;
      }
    } else if (token == "element") {
      std::string element_type;
      iss >> element_type;
      if (element_type == "vertex") {
        iss >> num_vertices;
        in_vertex_element = true;
        vertex_properties.clear();
      } else {
        in_vertex_element = false;
      }
    } else if (token == "property" && in_vertex_element) {
      std::string prop_type, prop_name;
      iss >> prop_type >> prop_name;
      vertex_properties.push_back({prop_name, prop_type});
    } else if (token == "end_header") {
      in_header = false;
      break;
    }
  }
  
  if (num_vertices == 0) {
    std::cerr << "错误: PLY文件未找到顶点数据" << std::endl;
    return false;
  }
  
  // 计算每个顶点的字节数
  size_t vertex_bytes = 0;
  int x_idx = -1, y_idx = -1, z_idx = -1;
  for (size_t i = 0; i < vertex_properties.size(); ++i) {
    const auto& prop = vertex_properties[i];
    size_t prop_size = 0;
    
    if (prop.type == "char" || prop.type == "uchar") prop_size = 1;
    else if (prop.type == "short" || prop.type == "ushort") prop_size = 2;
    else if (prop.type == "int" || prop.type == "uint" || prop.type == "float") prop_size = 4;
    else if (prop.type == "double") prop_size = 8;
    else {
      std::cerr << "警告: 未知的属性类型: " << prop.type << std::endl;
    }
    
    vertex_bytes += prop_size;
    
    // 记录x, y, z的位置
    if (prop.name == "x") x_idx = i;
    else if (prop.name == "y") y_idx = i;
    else if (prop.name == "z") z_idx = i;
  }
  
  if (x_idx < 0 || y_idx < 0 || z_idx < 0) {
    std::cerr << "错误: PLY文件未找到x, y, z属性" << std::endl;
    return false;
  }
  
  if (is_binary) {
    // 二进制格式
    file.close();
    file.open(filename, std::ios::binary);
    if (!file.is_open()) {
      return false;
    }
    
    // 找到end_header的位置
    file.seekg(0);
    std::string header_line;
    std::streampos header_end_pos = 0;
    while (std::getline(file, header_line)) {
      if (header_line.find("end_header") != std::string::npos) {
        header_end_pos = file.tellg();
        break;
      }
    }
    
    if (header_end_pos == 0) {
      std::cerr << "错误: PLY文件头部格式不正确" << std::endl;
      file.close();
      return false;
    }
    
    // 设置读取位置到头部结束后的位置
    file.seekg(header_end_pos);
    
    // 读取所有顶点数据
    std::vector<char> vertex_buffer(vertex_bytes);
    size_t x_offset = 0, y_offset = 0, z_offset = 0;
    size_t current_offset = 0;
    
    // 计算x, y, z的偏移量
    for (size_t i = 0; i < vertex_properties.size(); ++i) {
      const auto& prop = vertex_properties[i];
      size_t prop_size = 0;
      if (prop.type == "char" || prop.type == "uchar") prop_size = 1;
      else if (prop.type == "short" || prop.type == "ushort") prop_size = 2;
      else if (prop.type == "int" || prop.type == "uint" || prop.type == "float") prop_size = 4;
      else if (prop.type == "double") prop_size = 8;
      
      if (static_cast<int>(i) == x_idx) x_offset = current_offset;
      else if (static_cast<int>(i) == y_idx) y_offset = current_offset;
      else if (static_cast<int>(i) == z_idx) z_offset = current_offset;
      
      current_offset += prop_size;
    }
    
    // 读取每个顶点
    for (int i = 0; i < num_vertices; ++i) {
      file.read(vertex_buffer.data(), vertex_bytes);
      if (file.gcount() != static_cast<std::streamsize>(vertex_bytes)) {
        std::cerr << "警告: 读取顶点 " << i << " 时数据不完整" << std::endl;
        break;
      }
      
      // 根据属性类型读取x, y, z
      double x = 0, y = 0, z = 0;
      
      if (vertex_properties[x_idx].type == "float") {
        float val;
        std::memcpy(&val, vertex_buffer.data() + x_offset, sizeof(float));
        x = val;
      } else if (vertex_properties[x_idx].type == "double") {
        std::memcpy(&x, vertex_buffer.data() + x_offset, sizeof(double));
      }
      
      if (vertex_properties[y_idx].type == "float") {
        float val;
        std::memcpy(&val, vertex_buffer.data() + y_offset, sizeof(float));
        y = val;
      } else if (vertex_properties[y_idx].type == "double") {
        std::memcpy(&y, vertex_buffer.data() + y_offset, sizeof(double));
      }
      
      if (vertex_properties[z_idx].type == "float") {
        float val;
        std::memcpy(&val, vertex_buffer.data() + z_offset, sizeof(float));
        z = val;
      } else if (vertex_properties[z_idx].type == "double") {
        std::memcpy(&z, vertex_buffer.data() + z_offset, sizeof(double));
      }
      
      points.emplace_back(x, y, z);
    }
  } else {
    // ASCII格式
    for (int i = 0; i < num_vertices && std::getline(file, line); ++i) {
      std::istringstream iss(line);
      double x = 0, y = 0, z = 0;
      
      // 根据属性顺序读取（假设x, y, z在前三个位置）
      std::vector<double> values;
      double val;
      while (iss >> val) {
        values.push_back(val);
      }
      
      if (values.size() > static_cast<size_t>(x_idx)) x = values[x_idx];
      if (values.size() > static_cast<size_t>(y_idx)) y = values[y_idx];
      if (values.size() > static_cast<size_t>(z_idx)) z = values[z_idx];
      
      points.emplace_back(x, y, z);
    }
  }
  
  file.close();
  
  if (points.empty()) {
    std::cerr << "警告: PLY文件未包含有效的点云数据: " << filename << std::endl;
    return false;
  }
  
  return true;
}

/**
 * 加载XYZ格式点云文件（简单的文本格式，每行三个数字）
 */
bool LoadXYZPointCloud(const std::string& filename,
                       std::vector<fcl::Vector3d>& points) {
  points.clear();
  
  std::ifstream file(filename);
  if (!file.is_open()) {
    std::cerr << "错误: 无法打开XYZ文件: " << filename << std::endl;
    return false;
  }
  
  std::string line;
  while (std::getline(file, line)) {
    // 跳过空行和注释行
    if (line.empty() || line[0] == '#' || line[0] == '/') {
      continue;
    }
    
    std::istringstream iss(line);
    double x, y, z;
    if (iss >> x >> y >> z) {
      points.emplace_back(x, y, z);
    }
  }
  
  file.close();
  
  if (points.empty()) {
    std::cerr << "警告: XYZ文件未包含有效的点云数据: " << filename << std::endl;
    return false;
  }
  
  return true;
}

/**
 * 从点云创建FCL八叉树碰撞几何体（推荐方法）
 * 
 * 八叉树（Octree）比BVH更适合表示点云数据，因为：
 * 1. 点云通常是稀疏的，八叉树可以高效地表示空间占用
 * 2. 支持多分辨率表示，可以根据需要调整精度
 * 3. 对于大量点云，八叉树的内存效率更高
 * 4. 更适合动态更新和空间查询
 * 
 * 注意：需要FCL编译时启用octomap支持（FCL_HAVE_OCTOMAP）
 */
#ifdef FCL_HAVE_OCTOMAP
std::shared_ptr<fcl::OcTreed> CreateOctreeFromPointCloud(
    const std::vector<fcl::Vector3d>& points,
    double resolution = 0.05) {
  
  if (points.empty()) {
    return nullptr;
  }
  
  // 创建octomap的OcTree
  auto octree = std::make_shared<octomap::OcTree>(resolution);
  
  // 将点云插入到八叉树中（验证点是否有效）
  int valid_points = 0;
  for (const auto& point : points) {
    // 检查点是否有效（不是NaN或Inf）
    if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2]) ||
        std::isnan(point[0]) || std::isnan(point[1]) || std::isnan(point[2])) {
      continue;  // 跳过无效点
    }
    
    octomap::point3d pt(point[0], point[1], point[2]);
    octree->updateNode(pt, true);  // true表示占用
    valid_points++;
  }
  
  if (valid_points == 0) {
    std::cerr << "错误: 点云中没有有效的点" << std::endl;
    return nullptr;
  }
  
  std::cout << "有效点数量: " << valid_points << " / " << points.size() << std::endl;
  
  // 更新内部节点
  octree->updateInnerOccupancy();
  
  // 创建FCL的OcTree
  auto fcl_octree = std::make_shared<fcl::OcTreed>(octree);
  fcl_octree->computeLocalAABB();
  
    
  // 从toBoxes()计算实际范围（用于边界框计算）
  std::vector<std::array<double, 6>> boxes = fcl_octree->toBoxes();
  if (!boxes.empty()) {
    double min_x = boxes[0][0], min_y = boxes[0][1], min_z = boxes[0][2];
    double max_x = boxes[0][0], max_y = boxes[0][1], max_z = boxes[0][2];
    double max_size = boxes[0][3];
    
    for (const auto& box : boxes) {
      double half_size = box[3] * 0.5;
      min_x = std::min(min_x, box[0] - half_size);
      min_y = std::min(min_y, box[1] - half_size);
      min_z = std::min(min_z, box[2] - half_size);
      max_x = std::max(max_x, box[0] + half_size);
      max_y = std::max(max_y, box[1] + half_size);
      max_z = std::max(max_z, box[2] + half_size);
      max_size = std::max(max_size, box[3]);
    }
    
    std::cout << "八叉树实际范围 (从toBoxes计算): min=[" << min_x << ", " << min_y << ", " << min_z 
              << "], max=[" << max_x << ", " << max_y << ", " << max_z << "]" << std::endl;
    std::cout << "八叉树最大box尺寸: " << max_size << " 米" << std::endl;
  }
  
  return fcl_octree;
}
#endif

/**
 * 从点云创建FCL碰撞几何体（使用BVH模型，为每个点创建小球体）
 * 
 * 这是备选方案，当FCL不支持octomap时使用。
 * 
 * BVH vs 八叉树的选择：
 * - BVH：适合对象数量少但形状复杂的场景，静态几何体
 * - 八叉树：适合稀疏点云、需要动态更新、大量点云的场景（推荐用于点云）
 * 
 * 为了提高碰撞检测效率，我们将点云组织成BVH模型。
 * 每个点被表示为一个很小的立方体，然后使用BVH来加速碰撞检测。
 */
std::shared_ptr<fcl::BVHModel<fcl::OBBRSSd>> CreateBVHModelFromPointCloud(
    const std::vector<fcl::Vector3d>& points,
    double point_radius = 0.01) {
  
  if (points.empty()) {
    return nullptr;
  }
  
  // 为每个点创建一个小球体的顶点和三角形
  // 这里我们使用一个简化的方法：将每个点转换为一个小立方体（更容易用BVH表示）
  // 或者，我们可以为每个点创建一个球体，但需要更多的三角形
  
  // 方法：为每个点创建一个小的立方体（8个顶点，12个三角形）
  std::vector<fcl::Vector3d> vertices;
  std::vector<fcl::Triangle> triangles;
  
  // 为了避免点太多导致性能问题，我们可以对点云进行下采样
  // 这里先实现完整版本，后续可以优化
  
  const double half_size = point_radius;
  size_t base_vertex_idx = 0;
  
  int valid_points = 0;
  for (const auto& point : points) {
    // 检查点是否有效（不是NaN或Inf）
    if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2]) ||
        std::isnan(point[0]) || std::isnan(point[1]) || std::isnan(point[2])) {
      continue;  // 跳过无效点
    }
    
    // 为每个点创建一个小的立方体
    // 立方体的8个顶点
    vertices.push_back(fcl::Vector3d(point[0] - half_size, point[1] - half_size, point[2] - half_size));
    vertices.push_back(fcl::Vector3d(point[0] + half_size, point[1] - half_size, point[2] - half_size));
    vertices.push_back(fcl::Vector3d(point[0] + half_size, point[1] + half_size, point[2] - half_size));
    vertices.push_back(fcl::Vector3d(point[0] - half_size, point[1] + half_size, point[2] - half_size));
    vertices.push_back(fcl::Vector3d(point[0] - half_size, point[1] - half_size, point[2] + half_size));
    vertices.push_back(fcl::Vector3d(point[0] + half_size, point[1] - half_size, point[2] + half_size));
    vertices.push_back(fcl::Vector3d(point[0] + half_size, point[1] + half_size, point[2] + half_size));
    vertices.push_back(fcl::Vector3d(point[0] - half_size, point[1] + half_size, point[2] + half_size));
    valid_points++;
    
    // 立方体的12个三角形（6个面，每个面2个三角形）
    // 前面 (z = +half_size)
    triangles.push_back(fcl::Triangle(base_vertex_idx + 4, base_vertex_idx + 5, base_vertex_idx + 6));
    triangles.push_back(fcl::Triangle(base_vertex_idx + 4, base_vertex_idx + 6, base_vertex_idx + 7));
    // 后面 (z = -half_size)
    triangles.push_back(fcl::Triangle(base_vertex_idx + 0, base_vertex_idx + 3, base_vertex_idx + 2));
    triangles.push_back(fcl::Triangle(base_vertex_idx + 0, base_vertex_idx + 2, base_vertex_idx + 1));
    // 左面 (x = -half_size)
    triangles.push_back(fcl::Triangle(base_vertex_idx + 0, base_vertex_idx + 4, base_vertex_idx + 7));
    triangles.push_back(fcl::Triangle(base_vertex_idx + 0, base_vertex_idx + 7, base_vertex_idx + 3));
    // 右面 (x = +half_size)
    triangles.push_back(fcl::Triangle(base_vertex_idx + 1, base_vertex_idx + 2, base_vertex_idx + 6));
    triangles.push_back(fcl::Triangle(base_vertex_idx + 1, base_vertex_idx + 6, base_vertex_idx + 5));
    // 上面 (y = +half_size)
    triangles.push_back(fcl::Triangle(base_vertex_idx + 3, base_vertex_idx + 7, base_vertex_idx + 6));
    triangles.push_back(fcl::Triangle(base_vertex_idx + 3, base_vertex_idx + 6, base_vertex_idx + 2));
    // 下面 (y = -half_size)
    triangles.push_back(fcl::Triangle(base_vertex_idx + 0, base_vertex_idx + 1, base_vertex_idx + 5));
    triangles.push_back(fcl::Triangle(base_vertex_idx + 0, base_vertex_idx + 5, base_vertex_idx + 4));
    
    base_vertex_idx += 8;
  }
  
  if (valid_points == 0) {
    std::cerr << "错误: 点云中没有有效的点" << std::endl;
    return nullptr;
  }
  
  std::cout << "有效点数量: " << valid_points << " / " << points.size() << std::endl;
  
  // 创建BVH模型
  auto model = std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
  model->beginModel();
  model->addSubModel(vertices, triangles);
  model->endModel();
  
  return model;
}

/**
 * 加载点云文件（支持PLY和XYZ格式）
 */
bool LoadPointCloudFile(const std::string& filename,
                        std::vector<fcl::Vector3d>& points) {
  std::filesystem::path path(filename);
  std::string ext = path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  
  if (ext == ".ply") {
    return LoadPLYPointCloud(filename, points);
  } else if (ext == ".xyz") {
    return LoadXYZPointCloud(filename, points);
  } else {
    std::cerr << "错误: 不支持的点云文件格式: " << ext 
              << " (支持格式: .ply, .xyz)" << std::endl;
    return false;
  }
}

/**
 * 将URDF几何体转换为FCL几何体
 */
std::shared_ptr<fcl::CollisionGeometryd> ConvertURDFGeometryToFCL(
    const std::shared_ptr<urdf::Geometry>& urdf_geom,
    const std::string& urdf_file_path = "") {
  
  if (!urdf_geom) {
    return nullptr;
  }
  
  switch (urdf_geom->type) {
    case urdf::GeometryType::SPHERE: {
      auto sphere = std::dynamic_pointer_cast<urdf::Sphere>(urdf_geom);
      if (sphere) {
        return std::make_shared<fcl::Sphered>(sphere->radius);
      }
      break;
    }
    case urdf::GeometryType::BOX: {
      auto box = std::dynamic_pointer_cast<urdf::Box>(urdf_geom);
      if (box) {
        fcl::Vector3d size(box->dim.x, box->dim.y, box->dim.z);
        return std::make_shared<fcl::Boxd>(size);
      }
      break;
    }
    case urdf::GeometryType::CYLINDER: {
      auto cylinder = std::dynamic_pointer_cast<urdf::Cylinder>(urdf_geom);
      if (cylinder) {
        return std::make_shared<fcl::Cylinderd>(cylinder->radius, cylinder->length);
      }
      break;
    }
    case urdf::GeometryType::CAPSULE: {
      auto capsule = std::dynamic_pointer_cast<urdf::Capsule>(urdf_geom);
      if (capsule) {
        return std::make_shared<fcl::Capsuled>(capsule->radius, capsule->length);
      }
      break;
    }
    case urdf::GeometryType::MESH: {
      auto mesh = std::dynamic_pointer_cast<urdf::Mesh>(urdf_geom);
      if (mesh) {
        // 解析mesh文件路径
        std::string mesh_path = ResolveURDFMeshPath(urdf_file_path, mesh->filename);
        
        // 检查文件扩展名
        std::filesystem::path path_obj(mesh_path);
        std::string ext = path_obj.extension().string();
        
        // 转换为小写
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        
        if (ext == ".stl" || ext == ".STL") {
          // 加载STL文件并创建BVH模型
          auto bvh_model = CreateBVHModelFromSTL(mesh_path, mesh->scale);
          if (bvh_model && bvh_model->num_tris > 0) {
            std::cout << "成功加载STL mesh: " << mesh_path 
                      << " (顶点数: " << bvh_model->num_vertices
                      << ", 三角形数: " << bvh_model->num_tris << ")" << std::endl;
            return std::shared_ptr<fcl::CollisionGeometryd>(bvh_model);
          } else {
            std::cerr << "警告: 无法加载STL文件: " << mesh_path << std::endl;
          }
        } else {
          std::cerr << "警告: 不支持的mesh文件格式: " << ext 
                    << " (仅支持STL格式)" << std::endl;
        }
        
        // 如果加载失败，使用占位box
        fcl::Vector3d size(0.01, 0.01, 0.01);
        return std::make_shared<fcl::Boxd>(size);
      }
      break;
    }
    default:
      std::cerr << "警告: 未知的几何体类型" << std::endl;
      break;
  }
  
  return nullptr;
}

/**
 * 将URDF变换转换为FCL变换
 */
fcl::Transform3d ConvertURDFTransformToFCL(const urdf::Transform& urdf_tf) {
  fcl::Vector3d translation(
    urdf_tf.position.x,
    urdf_tf.position.y,
    urdf_tf.position.z);
  
  double roll, pitch, yaw;
  urdf_tf.rotation.getRpy(roll, pitch, yaw);
  
  // 创建旋转矩阵（使用 Eigen 的 AngleAxis）
  Eigen::Matrix3d rotation;
  rotation = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
             Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
             Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());


  fcl::Transform3d fcl_tf;
  fcl_tf.linear() = rotation;
  fcl_tf.translation() = translation;
  
  return fcl_tf;
}

/**
 * 将RBDL位姿转换为FCL变换
 */
fcl::Transform3d ConvertRBDLPoseToFCL(const Vector3d& position, const Matrix3d& orientation) {
  fcl::Transform3d fcl_tf;
  
  fcl_tf.linear() = orientation;
  fcl_tf.translation() = position;

  return fcl_tf;
}

#ifdef ENABLE_VISUALIZATION

// ========== 交互式可视化全局变量 ==========
namespace {
  // 机器人数据
  std::map<std::string, std::vector<std::shared_ptr<fcl::CollisionObjectd>>> g_link_collision_objects;
  fcl::Vector3d g_robot_center;
  double g_robot_max_size = 1.0;
  
  // 点云碰撞对象（用于可视化，确保与碰撞检测使用的数据一致）
  std::shared_ptr<fcl::CollisionObjectd> g_point_cloud_collision_object;
  
  // 点云的实际范围（用于边界框计算，避免使用异常的AABB）
  fcl::Vector3d g_point_cloud_min;
  fcl::Vector3d g_point_cloud_max;
  bool g_has_point_cloud_bounds = false;
  
  // 原始点云数据（用于可视化）
  std::vector<fcl::Vector3d> g_raw_point_cloud;
  bool g_show_raw_point_cloud = false;  // 是否显示原始点云
  bool g_show_octree = true;  // 是否显示八叉树/BVH（点云碰撞对象）
  bool g_show_robot_mesh = true;  // 是否显示机器人mesh
  
  // 相机状态
  double g_camera_angle_x = 0.0;  // 水平旋转角度（弧度）
  double g_camera_angle_y = 0.5;  // 垂直旋转角度（弧度）
  double g_camera_distance = 2.0;  // 相机距离
  double g_camera_distance_min = 0.1;
  double g_camera_distance_max = 100.0;
  fcl::Vector3d g_camera_target;  // 视角原点（相机看向的点），初始化为机器人中心
  
  // 鼠标状态
  int g_mouse_button = -1;
  int g_mouse_x = 0;
  int g_mouse_y = 0;
  
  // 窗口大小
  int g_window_width = 1920;
  int g_window_height = 1080;
  
  // 保存图片相关
  std::string g_save_image_path;
  bool g_image_saved = false;
}

/**
 * 绘制BVH mesh模型
 */
void DrawBVHMesh(const fcl::BVHModel<fcl::OBBRSSd>& model, 
                 const fcl::Transform3d& tf, 
                 float r, float g, float b) {
  glPushMatrix();
  
  // 应用变换
  Eigen::Matrix3d rot = tf.rotation();
  fcl::Vector3d trans = tf.translation();
  
  GLfloat matrix[16];
  matrix[0] = rot(0,0); matrix[4] = rot(0,1); matrix[8] = rot(0,2); matrix[12] = trans[0];
  matrix[1] = rot(1,0); matrix[5] = rot(1,1); matrix[9] = rot(1,2); matrix[13] = trans[1];
  matrix[2] = rot(2,0); matrix[6] = rot(2,1); matrix[10] = rot(2,2); matrix[14] = trans[2];
  matrix[3] = 0; matrix[7] = 0; matrix[11] = 0; matrix[15] = 1;
  
  glMultMatrixf(matrix);
  
  glColor3f(r, g, b);
  glBegin(GL_TRIANGLES);
  for (size_t i = 0; i < model.num_tris; ++i) {
    const fcl::Triangle& tri = model.tri_indices[i];
    for (int j = 0; j < 3; ++j) {
      const fcl::Vector3d& v = model.vertices[tri[j]];
      glVertex3d(v[0], v[1], v[2]);
    }
  }
  glEnd();
  
  glPopMatrix();
}

/**
 * 绘制Box
 */
void DrawBox(const fcl::Boxd& box, const fcl::Transform3d& tf, float r, float g, float b) {
  glPushMatrix();
  
  Eigen::Matrix3d rot = tf.rotation();
  fcl::Vector3d trans = tf.translation();
  
  GLfloat matrix[16];
  matrix[0] = rot(0,0); matrix[4] = rot(0,1); matrix[8] = rot(0,2); matrix[12] = trans[0];
  matrix[1] = rot(1,0); matrix[5] = rot(1,1); matrix[9] = rot(1,2); matrix[13] = trans[1];
  matrix[2] = rot(2,0); matrix[6] = rot(2,1); matrix[10] = rot(2,2); matrix[14] = trans[2];
  matrix[3] = 0; matrix[7] = 0; matrix[11] = 0; matrix[15] = 1;
  
  glMultMatrixf(matrix);
  
  glColor3f(r, g, b);
  
  double x = box.side[0] * 0.5;
  double y = box.side[1] * 0.5;
  double z = box.side[2] * 0.5;
  
  // 绘制box的各个面
  glBegin(GL_QUADS);
  
  // 前面
  glNormal3d(0, 0, 1);
  glVertex3d(-x, -y, z);
  glVertex3d(x, -y, z);
  glVertex3d(x, y, z);
  glVertex3d(-x, y, z);
  
  // 后面
  glNormal3d(0, 0, -1);
  glVertex3d(-x, -y, -z);
  glVertex3d(-x, y, -z);
  glVertex3d(x, y, -z);
  glVertex3d(x, -y, -z);
  
  // 左面
  glNormal3d(-1, 0, 0);
  glVertex3d(-x, -y, -z);
  glVertex3d(-x, -y, z);
  glVertex3d(-x, y, z);
  glVertex3d(-x, y, -z);
  
  // 右面
  glNormal3d(1, 0, 0);
  glVertex3d(x, -y, -z);
  glVertex3d(x, y, -z);
  glVertex3d(x, y, z);
  glVertex3d(x, -y, z);
  
  // 上面
  glNormal3d(0, 1, 0);
  glVertex3d(-x, y, -z);
  glVertex3d(-x, y, z);
  glVertex3d(x, y, z);
  glVertex3d(x, y, -z);
  
  // 下面
  glNormal3d(0, -1, 0);
  glVertex3d(-x, -y, -z);
  glVertex3d(x, -y, -z);
  glVertex3d(x, -y, z);
  glVertex3d(-x, -y, z);
  
  glEnd();
  
  glPopMatrix();
}

/**
 * 绘制Sphere
 */
void DrawSphere(const fcl::Sphered& sphere, const fcl::Transform3d& tf, float r, float g, float b) {
  glPushMatrix();
  
  Eigen::Matrix3d rot = tf.rotation();
  fcl::Vector3d trans = tf.translation();
  
  GLfloat matrix[16];
  matrix[0] = rot(0,0); matrix[4] = rot(0,1); matrix[8] = rot(0,2); matrix[12] = trans[0];
  matrix[1] = rot(1,0); matrix[5] = rot(1,1); matrix[9] = rot(1,2); matrix[13] = trans[1];
  matrix[2] = rot(2,0); matrix[6] = rot(2,1); matrix[10] = rot(2,2); matrix[14] = trans[2];
  matrix[3] = 0; matrix[7] = 0; matrix[11] = 0; matrix[15] = 1;
  
  glMultMatrixf(matrix);
  
  glColor3f(r, g, b);
  
  GLUquadricObj* quadric = gluNewQuadric();
  gluSphere(quadric, sphere.radius, 32, 32);
  gluDeleteQuadric(quadric);
  
  glPopMatrix();
}

/**
 * 绘制Cylinder
 */
void DrawCylinder(const fcl::Cylinderd& cylinder, const fcl::Transform3d& tf, float r, float g, float b) {
  glPushMatrix();
  
  Eigen::Matrix3d rot = tf.rotation();
  fcl::Vector3d trans = tf.translation();
  
  GLfloat matrix[16];
  matrix[0] = rot(0,0); matrix[4] = rot(0,1); matrix[8] = rot(0,2); matrix[12] = trans[0];
  matrix[1] = rot(1,0); matrix[5] = rot(1,1); matrix[9] = rot(1,2); matrix[13] = trans[1];
  matrix[2] = rot(2,0); matrix[6] = rot(2,1); matrix[10] = rot(2,2); matrix[14] = trans[2];
  matrix[3] = 0; matrix[7] = 0; matrix[11] = 0; matrix[15] = 1;
  
  glMultMatrixf(matrix);
  
  // 旋转使圆柱体沿着Z轴
  glRotated(90, 1, 0, 0);
  
  glColor3f(r, g, b);
  
  GLUquadricObj* quadric = gluNewQuadric();
  gluCylinder(quadric, cylinder.radius, cylinder.radius, cylinder.lz, 32, 1);
  gluDeleteQuadric(quadric);
  
  glPopMatrix();
}

/**
 * 绘制Capsule
 */
void DrawCapsule(const fcl::Capsuled& capsule, const fcl::Transform3d& tf, float r, float g, float b) {
  glPushMatrix();
  
  Eigen::Matrix3d rot = tf.rotation();
  fcl::Vector3d trans = tf.translation();
  
  GLfloat matrix[16];
  matrix[0] = rot(0,0); matrix[4] = rot(0,1); matrix[8] = rot(0,2); matrix[12] = trans[0];
  matrix[1] = rot(1,0); matrix[5] = rot(1,1); matrix[9] = rot(1,2); matrix[13] = trans[1];
  matrix[2] = rot(2,0); matrix[6] = rot(2,1); matrix[10] = rot(2,2); matrix[14] = trans[2];
  matrix[3] = 0; matrix[7] = 0; matrix[11] = 0; matrix[15] = 1;
  
  glMultMatrixf(matrix);
  
  // 旋转使胶囊沿着Z轴
  glRotated(90, 1, 0, 0);
  
  glColor3f(r, g, b);
  
  GLUquadricObj* quadric = gluNewQuadric();
  double half_length = capsule.lz * 0.5;
  
  // 绘制圆柱部分
  gluCylinder(quadric, capsule.radius, capsule.radius, capsule.lz, 32, 1);
  
  // 绘制上端半球
  glPushMatrix();
  glTranslated(0, 0, half_length);
  gluSphere(quadric, capsule.radius, 32, 16);
  glPopMatrix();
  
  // 绘制下端半球
  glPushMatrix();
  glTranslated(0, 0, -half_length);
  gluSphere(quadric, capsule.radius, 32, 16);
  glPopMatrix();
  
  gluDeleteQuadric(quadric);
  
  glPopMatrix();
}

/**
 * 绘制几何体（根据类型调用相应的绘制函数）
 */
void DrawGeometry(const std::shared_ptr<const fcl::CollisionGeometryd>& geom,
                  const fcl::Transform3d& tf,
                  float r, float g, float b) {
  if (!geom) return;
  
  // 使用 NODE_TYPE 来区分几何体类型
  fcl::NODE_TYPE node_type = geom->getNodeType();
  
  switch (node_type) {
    case fcl::GEOM_BOX: {
      auto box = std::dynamic_pointer_cast<const fcl::Boxd>(geom);
      if (box) {
        DrawBox(*box, tf, r, g, b);
      }
      break;
    }
    case fcl::GEOM_SPHERE: {
      auto sphere = std::dynamic_pointer_cast<const fcl::Sphered>(geom);
      if (sphere) {
        DrawSphere(*sphere, tf, r, g, b);
      }
      break;
    }
    case fcl::GEOM_CYLINDER: {
      auto cylinder = std::dynamic_pointer_cast<const fcl::Cylinderd>(geom);
      if (cylinder) {
        DrawCylinder(*cylinder, tf, r, g, b);
      }
      break;
    }
    case fcl::GEOM_CAPSULE: {
      auto capsule = std::dynamic_pointer_cast<const fcl::Capsuled>(geom);
      if (capsule) {
        DrawCapsule(*capsule, tf, r, g, b);
      }
      break;
    }
    default:
      // 检查是否是BVH模型（mesh）
      if (geom->getObjectType() == fcl::OT_BVH) {
        auto bvh = std::dynamic_pointer_cast<const fcl::BVHModel<fcl::OBBRSSd>>(geom);
        if (bvh && bvh->num_tris > 0) {
          DrawBVHMesh(*bvh, tf, r, g, b);
        }
      }
      break;
  }
}

/**
 * 绘制八叉树（通过toBoxes()获取所有占用的box并绘制）
 */
#ifdef FCL_HAVE_OCTOMAP
void DrawOctree(const fcl::OcTreed& octree, const fcl::Transform3d& tf, float r, float g, float b) {
  // 获取八叉树的所有占用box
  std::vector<std::array<double, 6>> boxes = octree.toBoxes();
  
  if (boxes.empty()) {
    return;
  }
  
  glEnable(GL_LIGHTING);
  glColor3f(r, g, b);
  
  // 应用变换
  Eigen::Matrix3d rot = tf.rotation();
  fcl::Vector3d trans = tf.translation();
  
  GLfloat matrix[16];
  matrix[0] = rot(0,0); matrix[4] = rot(0,1); matrix[8] = rot(0,2); matrix[12] = trans[0];
  matrix[1] = rot(1,0); matrix[5] = rot(1,1); matrix[9] = rot(1,2); matrix[13] = trans[1];
  matrix[2] = rot(2,0); matrix[6] = rot(2,1); matrix[10] = rot(2,2); matrix[14] = trans[2];
  matrix[3] = 0; matrix[7] = 0; matrix[11] = 0; matrix[15] = 1;
  
  glPushMatrix();
  glMultMatrixf(matrix);
  
  // 绘制每个box
  // toBoxes()返回格式: {x, y, z, size, cost, threshold}
  // x, y, z是box的中心，size是box的尺寸（立方体）
  int drawn_boxes = 0;
  int skipped_boxes = 0;
  for (const auto& box_data : boxes) {
    double x = box_data[0];
    double y = box_data[1];
    double z = box_data[2];
    double size = box_data[3];
    
    // 验证box的大小和位置是否合理（避免绘制异常大的box）
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || 
        !std::isfinite(size) || size <= 0 || size > 100.0) {
      skipped_boxes++;
      continue;  // 跳过异常的box
    }
    
    double half_size = size * 0.5;
    
    glPushMatrix();
    glTranslated(x, y, z);
    
    // 绘制立方体（填充模式，带边框）
    // 先绘制填充的面
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glBegin(GL_QUADS);
    
    // 前面
    glNormal3d(0, 0, 1);
    glVertex3d(-half_size, -half_size, half_size);
    glVertex3d(half_size, -half_size, half_size);
    glVertex3d(half_size, half_size, half_size);
    glVertex3d(-half_size, half_size, half_size);
    
    // 后面
    glNormal3d(0, 0, -1);
    glVertex3d(-half_size, -half_size, -half_size);
    glVertex3d(-half_size, half_size, -half_size);
    glVertex3d(half_size, half_size, -half_size);
    glVertex3d(half_size, -half_size, -half_size);
    
    // 左面
    glNormal3d(-1, 0, 0);
    glVertex3d(-half_size, -half_size, -half_size);
    glVertex3d(-half_size, -half_size, half_size);
    glVertex3d(-half_size, half_size, half_size);
    glVertex3d(-half_size, half_size, -half_size);
    
    // 右面
    glNormal3d(1, 0, 0);
    glVertex3d(half_size, -half_size, -half_size);
    glVertex3d(half_size, half_size, -half_size);
    glVertex3d(half_size, half_size, half_size);
    glVertex3d(half_size, -half_size, half_size);
    
    // 上面
    glNormal3d(0, 1, 0);
    glVertex3d(-half_size, half_size, -half_size);
    glVertex3d(-half_size, half_size, half_size);
    glVertex3d(half_size, half_size, half_size);
    glVertex3d(half_size, half_size, -half_size);
    
    // 下面
    glNormal3d(0, -1, 0);
    glVertex3d(-half_size, -half_size, -half_size);
    glVertex3d(half_size, -half_size, -half_size);
    glVertex3d(half_size, -half_size, half_size);
    glVertex3d(-half_size, -half_size, half_size);
    
    glEnd();
    
    // 绘制边框（线框模式，更清晰）
    glDisable(GL_LIGHTING);
    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    glLineWidth(1.0);
    glColor3f(r * 0.5f, g * 0.5f, b * 0.5f);  // 边框颜色稍深
    
    glBegin(GL_LINES);
    // 绘制12条边
    glVertex3d(-half_size, -half_size, -half_size); glVertex3d(half_size, -half_size, -half_size);
    glVertex3d(half_size, -half_size, -half_size); glVertex3d(half_size, half_size, -half_size);
    glVertex3d(half_size, half_size, -half_size); glVertex3d(-half_size, half_size, -half_size);
    glVertex3d(-half_size, half_size, -half_size); glVertex3d(-half_size, -half_size, -half_size);
    
    glVertex3d(-half_size, -half_size, half_size); glVertex3d(half_size, -half_size, half_size);
    glVertex3d(half_size, -half_size, half_size); glVertex3d(half_size, half_size, half_size);
    glVertex3d(half_size, half_size, half_size); glVertex3d(-half_size, half_size, half_size);
    glVertex3d(-half_size, half_size, half_size); glVertex3d(-half_size, -half_size, half_size);
    
    glVertex3d(-half_size, -half_size, -half_size); glVertex3d(-half_size, -half_size, half_size);
    glVertex3d(half_size, -half_size, -half_size); glVertex3d(half_size, -half_size, half_size);
    glVertex3d(half_size, half_size, -half_size); glVertex3d(half_size, half_size, half_size);
    glVertex3d(-half_size, half_size, -half_size); glVertex3d(-half_size, half_size, half_size);
    glEnd();
    
    glEnable(GL_LIGHTING);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glColor3f(r, g, b);  // 恢复颜色
    
    glPopMatrix();
    drawn_boxes++;
  }
  
  glPopMatrix();
  
  // 只在第一次绘制时输出警告（如果有异常box）
  static bool first_draw = true;
  if (first_draw && skipped_boxes > 0) {
    std::cerr << "警告: 跳过了 " << skipped_boxes << " 个异常的box（大小或位置不合理）" << std::endl;
    first_draw = false;
  }
  if (first_draw) {
    first_draw = false;
  }
}
#endif

/**
 * 绘制原始点云（简单的点绘制）
 */
void DrawRawPointCloud(const std::vector<fcl::Vector3d>& points, float r, float g, float b, float point_size = 2.0f) {
  if (points.empty()) {
    return;
  }
  
  glDisable(GL_LIGHTING);
  glColor3f(r, g, b);
  glPointSize(point_size);
  
  glBegin(GL_POINTS);
  for (const auto& point : points) {
    // 验证点是否有效
    if (std::isfinite(point[0]) && std::isfinite(point[1]) && std::isfinite(point[2]) &&
        !std::isnan(point[0]) && !std::isnan(point[1]) && !std::isnan(point[2])) {
      glVertex3d(point[0], point[1], point[2]);
    }
  }
  glEnd();
  
  glEnable(GL_LIGHTING);
  glPointSize(1.0f);
}

/**
 * 绘制点云碰撞对象（根据类型选择绘制方式）
 * - 如果是八叉树，绘制八叉树的box
 * - 如果是BVH，绘制BVH模型
 */
void DrawPointCloudCollisionObject(const std::shared_ptr<fcl::CollisionObjectd>& obj, float r, float g, float b) {
  if (!obj || !obj->collisionGeometry()) {
    std::cerr << "警告: 点云碰撞对象为空或没有几何体" << std::endl;
    return;
  }
  
  fcl::Transform3d tf = obj->getTransform();
  fcl::OBJECT_TYPE obj_type = obj->collisionGeometry()->getObjectType();
  
  // 检查是否是八叉树
#ifdef FCL_HAVE_OCTOMAP
  if (obj_type == fcl::OT_OCTREE) {
    auto octree = std::dynamic_pointer_cast<const fcl::OcTreed>(obj->collisionGeometry());
    if (octree) {
      DrawOctree(*octree, tf, r, g, b);
      return;
    } else {
      std::cerr << "警告: 无法将碰撞几何体转换为OcTreed" << std::endl;
    }
  }
#endif
  
  // 检查是否是BVH模型
  if (obj_type == fcl::OT_BVH) {
    auto bvh = std::dynamic_pointer_cast<const fcl::BVHModel<fcl::OBBRSSd>>(obj->collisionGeometry());
    if (bvh && bvh->num_tris > 0) {
      DrawBVHMesh(*bvh, tf, r, g, b);
      return;
    } else {
      std::cerr << "警告: BVH模型无效或没有三角形" << std::endl;
    }
  }
  
  // 其他类型，使用通用绘制函数
  std::cerr << "警告: 未知的点云碰撞对象类型: " << obj_type << std::endl;
  DrawGeometry(obj->collisionGeometry(), tf, r, g, b);
}

/**
 * 保存截图到PPM文件
 */
void SaveScreenshot(const char* filename, int width, int height) {
  // 确保所有绘制命令都已执行
  glFinish();
  
  unsigned char* pixels = new unsigned char[width * height * 3];
  glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels);
  
  // 检查文件扩展名，如果是.png则保存为PPM但提示用户
  std::string filename_str(filename);
  std::string ext = filename_str.substr(filename_str.find_last_of("."));
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  
  std::string output_file = filename_str;
  if (ext == ".png") {
    // 如果用户指定了.png，我们保存为PPM但使用.ppm扩展名
    output_file = filename_str.substr(0, filename_str.find_last_of(".")) + ".ppm";
    std::cout << "注意: OpenGL直接保存为PPM格式，已保存为: " << output_file << std::endl;
    std::cout << "      可以使用以下命令转换为PNG: convert " << output_file << " " << filename_str << std::endl;
  }
  
  // 保存为PPM格式
  std::ofstream file(output_file, std::ios::binary);
  if (!file.is_open()) {
    std::cerr << "错误: 无法打开文件进行写入: " << output_file << std::endl;
    delete[] pixels;
    return;
  }
  
  file << "P6\n" << width << " " << height << "\n255\n";
  
  // 垂直翻转（OpenGL原点在左下，PPM原点在左上）
  for (int y = height - 1; y >= 0; --y) {
    file.write((char*)(pixels + y * width * 3), width * 3);
  }
  
  file.close();
  delete[] pixels;
  
  std::cout << "截图已保存到: " << output_file << std::endl;
}

/**
 * 检查数值是否有效（不是NaN或Inf）
 */
bool IsValidValue(double val) {
  return std::isfinite(val) && !std::isnan(val);
}

/**
 * 检查AABB是否有效
 */
bool IsValidAABB(const fcl::AABBd& aabb) {
  return IsValidValue(aabb.min_[0]) && IsValidValue(aabb.min_[1]) && IsValidValue(aabb.min_[2]) &&
         IsValidValue(aabb.max_[0]) && IsValidValue(aabb.max_[1]) && IsValidValue(aabb.max_[2]) &&
         aabb.min_[0] <= aabb.max_[0] && aabb.min_[1] <= aabb.max_[1] && aabb.min_[2] <= aabb.max_[2];
}

/**
 * 计算所有链接的边界框，用于自动调整相机视角
 */
void ComputeRobotBounds(
    const std::map<std::string, std::vector<std::shared_ptr<fcl::CollisionObjectd>>>& link_collision_objects,
    const std::shared_ptr<fcl::CollisionObjectd>& point_cloud_collision_object,
    fcl::Vector3d& min_bound,
    fcl::Vector3d& max_bound) {
  
  bool first = true;
  
  // 计算机器人链接的边界框
  for (const auto& [link_name, objects] : link_collision_objects) {
    for (const auto& obj : objects) {
      if (!obj || !obj->collisionGeometry()) {
        continue;
      }
      
      try {
        fcl::AABBd aabb = obj->getAABB();
        
        // 验证AABB是否有效
        if (!IsValidAABB(aabb)) {
          std::cerr << "警告: 链接 " << link_name << " 的AABB无效，跳过" << std::endl;
          continue;
        }
        
        if (first) {
          min_bound = aabb.min_;
          max_bound = aabb.max_;
          first = false;
        } else {
          min_bound = min_bound.cwiseMin(aabb.min_);
          max_bound = max_bound.cwiseMax(aabb.max_);
        }
      } catch (const std::exception& e) {
        std::cerr << "警告: 获取链接 " << link_name << " 的AABB时出错: " << e.what() << std::endl;
        continue;
      }
    }
  }
  
  // 包含点云碰撞对象的边界框
  // 注意：八叉树的AABB基于理论最大范围计算，可能异常大（如3276.8米）
  // 应该从toBoxes()计算实际范围，或者使用点云的实际范围
  if (point_cloud_collision_object && point_cloud_collision_object->collisionGeometry()) {
    // 优先使用点云的实际范围（从原始点云计算，最可靠）
    if (g_has_point_cloud_bounds) {
      if (first) {
        min_bound = g_point_cloud_min;
        max_bound = g_point_cloud_max;
        first = false;
      } else {
        min_bound = min_bound.cwiseMin(g_point_cloud_min);
        max_bound = max_bound.cwiseMax(g_point_cloud_max);
      }
      // 使用点云实际范围计算边界框（调试信息已移除，避免在渲染循环中打印）
    } else {
      bool used_octree_bounds = false;
      // 如果没有点云范围，尝试从八叉树的toBoxes()计算实际范围
#ifdef FCL_HAVE_OCTOMAP
      if (point_cloud_collision_object->collisionGeometry()->getObjectType() == fcl::OT_OCTREE) {
        auto octree = std::dynamic_pointer_cast<const fcl::OcTreed>(point_cloud_collision_object->collisionGeometry());
        if (octree) {
          std::vector<std::array<double, 6>> boxes = octree->toBoxes();
          if (!boxes.empty()) {
            double min_x = boxes[0][0], min_y = boxes[0][1], min_z = boxes[0][2];
            double max_x = boxes[0][0], max_y = boxes[0][1], max_z = boxes[0][2];
            
            for (const auto& box : boxes) {
              double half_size = box[3] * 0.5;
              min_x = std::min(min_x, box[0] - half_size);
              min_y = std::min(min_y, box[1] - half_size);
              min_z = std::min(min_z, box[2] - half_size);
              max_x = std::max(max_x, box[0] + half_size);
              max_y = std::max(max_y, box[1] + half_size);
              max_z = std::max(max_z, box[2] + half_size);
            }
            
            fcl::Vector3d octree_min(min_x, min_y, min_z);
            fcl::Vector3d octree_max(max_x, max_y, max_z);
            
            if (first) {
              min_bound = octree_min;
              max_bound = octree_max;
              first = false;
            } else {
              min_bound = min_bound.cwiseMin(octree_min);
              max_bound = max_bound.cwiseMax(octree_max);
            }
            // 从八叉树toBoxes()计算实际范围（调试信息已移除）
            used_octree_bounds = true;  // 标记已使用八叉树范围
          }
        }
      }
#endif
      
      // 如果没有使用八叉树范围，最后尝试使用AABB，但需要验证其合理性
      if (!used_octree_bounds) {
      try {
        fcl::AABBd aabb = point_cloud_collision_object->getAABB();
        
        // 验证AABB是否有效且合理（大小不超过1000米）
        if (IsValidAABB(aabb)) {
          double aabb_size_x = aabb.max_[0] - aabb.min_[0];
          double aabb_size_y = aabb.max_[1] - aabb.min_[1];
          double aabb_size_z = aabb.max_[2] - aabb.min_[2];
          double max_aabb_size = std::max({aabb_size_x, aabb_size_y, aabb_size_z});
          
          if (max_aabb_size > 1000.0) {
            std::cerr << "警告: 点云碰撞对象的AABB异常大 (" << max_aabb_size 
                      << " 米)，这是八叉树的理论最大范围，不是实际范围。跳过以避免边界框计算错误。" << std::endl;
            std::cerr << "      建议：使用点云的实际范围或从toBoxes()计算范围" << std::endl;
          } else {
            if (first) {
              min_bound = aabb.min_;
              max_bound = aabb.max_;
              first = false;
            } else {
              min_bound = min_bound.cwiseMin(aabb.min_);
              max_bound = max_bound.cwiseMax(aabb.max_);
            }
          }
        } else {
          std::cerr << "警告: 点云碰撞对象的AABB无效，跳过" << std::endl;
        }
      } catch (const std::exception& e) {
        std::cerr << "警告: 获取点云碰撞对象的AABB时出错: " << e.what() << std::endl;
      }
      }
    }
  }
  
  // 验证最终边界框是否有效
  if (!first) {
    bool valid = true;
    for (int i = 0; i < 3; ++i) {
      if (!IsValidValue(min_bound[i]) || !IsValidValue(max_bound[i])) {
        valid = false;
        break;
      }
    }
    
    if (!valid || max_bound[0] - min_bound[0] > 1e10 || 
        max_bound[1] - min_bound[1] > 1e10 || 
        max_bound[2] - min_bound[2] > 1e10) {
      std::cerr << "警告: 计算的边界框无效，使用默认值" << std::endl;
      first = true;  // 重置，使用默认值
    }
  }
  
  if (first) {
    min_bound = fcl::Vector3d(-1, -1, -1);
    max_bound = fcl::Vector3d(1, 1, 1);
  }
}

/**
 * 渲染机器人并保存图片
 */
void RenderAndSaveRobotImage(
    const std::map<std::string, std::vector<std::shared_ptr<fcl::CollisionObjectd>>>& link_collision_objects,
    const std::shared_ptr<fcl::CollisionObjectd>& point_cloud_collision_object,
    const std::string& output_filename,
    int image_width = 1920,
    int image_height = 1080) {
  
  // 注意：点云范围（g_point_cloud_min, g_point_cloud_max, g_has_point_cloud_bounds）
  // 应该在加载点云时已经设置，这里不需要重新设置
  
  // 初始化OpenGL
  int argc = 1;
  char* argv[] = {(char*)"self_collision_check"};
  glutInit(&argc, argv);
  
  // 使用双缓冲模式，渲染后交换缓冲区
  glutInitDisplayMode(GLUT_RGB | GLUT_DEPTH | GLUT_DOUBLE);
  glutInitWindowSize(image_width, image_height);
  glutInitWindowPosition(0, 0);
  
  // 创建窗口（可能需要窗口可见才能正确渲染）
  int window_id = glutCreateWindow("Robot Visualization");
  
  glEnable(GL_DEPTH_TEST);
  glClearColor(1.0, 1.0, 1.0, 1.0);  // 白色背景
  
  // 清除屏幕
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  
  // 设置投影矩阵
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  gluPerspective(45.0, (double)image_width / image_height, 0.1, 1000.0);
  
  // 设置模型视图矩阵
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();
  
  // 计算机器人边界框（包含点云碰撞对象）
  fcl::Vector3d min_bound, max_bound;
  ComputeRobotBounds(link_collision_objects, point_cloud_collision_object, min_bound, max_bound);
  
  // 计算中心点和尺寸
  fcl::Vector3d center = (min_bound + max_bound) * 0.5;
  fcl::Vector3d size = max_bound - min_bound;
  double max_size = std::max({size[0], size[1], size[2]});
  
  if (max_size < 0.1) {
    max_size = 1.0;
  }
  
  // 计算相机位置（从斜上方看向中心）
  double camera_distance = max_size * 2.0;
  double camera_x = center[0] + camera_distance * 0.7;
  double camera_y = center[1] + camera_distance * 0.7;
  double camera_z = center[2] + camera_distance * 0.5;
  
  gluLookAt(camera_x, camera_y, camera_z,  // 相机位置
            center[0], center[1], center[2],  // 看向的点
            0, 0, 1);  // 上方向
  
  // 启用光照
  glEnable(GL_LIGHTING);
  glEnable(GL_LIGHT0);
  
  GLfloat light_pos[4] = {static_cast<GLfloat>(camera_x), 
                          static_cast<GLfloat>(camera_y), 
                          static_cast<GLfloat>(camera_z), 1.0f};
  glLightfv(GL_LIGHT0, GL_POSITION, light_pos);
  
  GLfloat light_ambient[4] = {0.3f, 0.3f, 0.3f, 1.0f};
  GLfloat light_diffuse[4] = {0.7f, 0.7f, 0.7f, 1.0f};
  glLightfv(GL_LIGHT0, GL_AMBIENT, light_ambient);
  glLightfv(GL_LIGHT0, GL_DIFFUSE, light_diffuse);
  
  glEnable(GL_COLOR_MATERIAL);
  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
  
  // 绘制坐标轴
  glDisable(GL_LIGHTING);
  glLineWidth(2.0);
  glBegin(GL_LINES);
  glColor3f(1, 0, 0); glVertex3d(0, 0, 0); glVertex3d(max_size * 0.1, 0, 0);  // X轴 - 红色
  glColor3f(0, 1, 0); glVertex3d(0, 0, 0); glVertex3d(0, max_size * 0.1, 0);  // Y轴 - 绿色
  glColor3f(0, 0, 1); glVertex3d(0, 0, 0); glVertex3d(0, 0, max_size * 0.1);  // Z轴 - 蓝色
  glEnd();
  glLineWidth(1.0);
  glEnable(GL_LIGHTING);
  
  // 绘制点云碰撞对象（如果存在）- 绘制实际用于碰撞检测的几何体（八叉树或BVH）
  // 注意：RenderAndSaveRobotImage总是显示所有内容，不提供切换功能
  if (point_cloud_collision_object) {
    DrawPointCloudCollisionObject(point_cloud_collision_object, 0.5f, 0.5f, 0.5f);  // 灰色
  }
  
  // 绘制所有链接
  std::vector<float> colors = {
    0.8f, 0.2f, 0.2f,  // 红色
    0.2f, 0.8f, 0.2f,  // 绿色
    0.2f, 0.2f, 0.8f,  // 蓝色
    0.8f, 0.8f, 0.2f,  // 黄色
    0.8f, 0.2f, 0.8f,  // 紫色
    0.2f, 0.8f, 0.8f,  // 青色
  };
  
  int color_idx = 0;
  for (const auto& [link_name, objects] : link_collision_objects) {
    float r = colors[color_idx % (colors.size() / 3) * 3];
    float g = colors[color_idx % (colors.size() / 3) * 3 + 1];
    float b = colors[color_idx % (colors.size() / 3) * 3 + 2];
    color_idx++;
    
    for (const auto& obj : objects) {
      DrawGeometry(obj->collisionGeometry(), obj->getTransform(), r, g, b);
    }
  }
  
  // 确保所有渲染命令都执行完成
  glFlush();
  
  // 交换缓冲区（双缓冲模式下必须）
  glutSwapBuffers();
  
  // 等待一帧时间，确保缓冲区交换完成
  glFinish();
  
  // 保存截图
  SaveScreenshot(output_filename.c_str(), image_width, image_height);
  
  // 清理资源
  glutDestroyWindow(window_id);
  
  // 给系统一点时间处理窗口销毁
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

/**
 * 显示回调函数 - 渲染场景
 */
void DisplayCallback() {
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  
  // 设置投影矩阵
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  gluPerspective(45.0, (double)g_window_width / g_window_height, 0.1, 1000.0);
  
  // 设置模型视图矩阵
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();
  
  // 计算相机位置（球坐标系，相对于视角原点）
  double camera_x = g_camera_target[0] + g_camera_distance * cos(g_camera_angle_y) * cos(g_camera_angle_x);
  double camera_y = g_camera_target[1] + g_camera_distance * cos(g_camera_angle_y) * sin(g_camera_angle_x);
  double camera_z = g_camera_target[2] + g_camera_distance * sin(g_camera_angle_y);
  
  gluLookAt(camera_x, camera_y, camera_z,  // 相机位置
            g_camera_target[0], g_camera_target[1], g_camera_target[2],  // 看向的点（视角原点）
            0, 0, 1);  // 上方向
  
  // 启用光照
  glEnable(GL_LIGHTING);
  glEnable(GL_LIGHT0);
  
  GLfloat light_pos[4] = {static_cast<GLfloat>(camera_x), 
                          static_cast<GLfloat>(camera_y), 
                          static_cast<GLfloat>(camera_z), 1.0f};
  glLightfv(GL_LIGHT0, GL_POSITION, light_pos);
  
  GLfloat light_ambient[4] = {0.3f, 0.3f, 0.3f, 1.0f};
  GLfloat light_diffuse[4] = {0.7f, 0.7f, 0.7f, 1.0f};
  glLightfv(GL_LIGHT0, GL_AMBIENT, light_ambient);
  glLightfv(GL_LIGHT0, GL_DIFFUSE, light_diffuse);
  
  glEnable(GL_COLOR_MATERIAL);
  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
  
  // 绘制坐标轴
  glDisable(GL_LIGHTING);
  glLineWidth(2.0);
  glBegin(GL_LINES);
  glColor3f(1, 0, 0); 
  glVertex3d(g_robot_center[0], g_robot_center[1], g_robot_center[2]); 
  glVertex3d(g_robot_center[0] + g_robot_max_size * 0.1, g_robot_center[1], g_robot_center[2]);  // X轴 - 红色
  glColor3f(0, 1, 0); 
  glVertex3d(g_robot_center[0], g_robot_center[1], g_robot_center[2]); 
  glVertex3d(g_robot_center[0], g_robot_center[1] + g_robot_max_size * 0.1, g_robot_center[2]);  // Y轴 - 绿色
  glColor3f(0, 0, 1); 
  glVertex3d(g_robot_center[0], g_robot_center[1], g_robot_center[2]); 
  glVertex3d(g_robot_center[0], g_robot_center[1], g_robot_center[2] + g_robot_max_size * 0.1);  // Z轴 - 蓝色
  glEnd();
  glLineWidth(1.0);
  glEnable(GL_LIGHTING);
  
  // 绘制原始点云（如果启用）
  if (g_show_raw_point_cloud && !g_raw_point_cloud.empty()) {
    DrawRawPointCloud(g_raw_point_cloud, 1.0f, 0.0f, 0.0f, 2.0f);  // 红色点
  }
  
  // 绘制点云碰撞对象（如果存在且启用）- 绘制实际用于碰撞检测的几何体（八叉树或BVH）
  if (g_show_octree && g_point_cloud_collision_object) {
    DrawPointCloudCollisionObject(g_point_cloud_collision_object, 0.5f, 0.5f, 0.5f);  // 灰色
  }
  
  // 绘制所有链接（如果启用）
  if (g_show_robot_mesh) {
    std::vector<float> colors = {
      0.8f, 0.2f, 0.2f,  // 红色
      0.2f, 0.8f, 0.2f,  // 绿色
      0.2f, 0.2f, 0.8f,  // 蓝色
      0.8f, 0.8f, 0.2f,  // 黄色
      0.8f, 0.2f, 0.8f,  // 紫色
      0.2f, 0.8f, 0.8f,  // 青色
    };
    
    int color_idx = 0;
    for (const auto& [link_name, objects] : g_link_collision_objects) {
      float r = colors[color_idx % (colors.size() / 3) * 3];
      float g = colors[color_idx % (colors.size() / 3) * 3 + 1];
      float b = colors[color_idx % (colors.size() / 3) * 3 + 2];
      color_idx++;
      
      for (const auto& obj : objects) {
        DrawGeometry(obj->collisionGeometry(), obj->getTransform(), r, g, b);
      }
    }
  }
  
  // 移除调试输出，避免在渲染循环中打印
  
  glutSwapBuffers();
  
  // 如果需要在第一次显示后保存图片
  if (!g_image_saved && !g_save_image_path.empty()) {
    // 确保所有渲染命令都执行完成
    glFinish();
    // 保存截图
    SaveScreenshot(g_save_image_path.c_str(), g_window_width, g_window_height);
    g_image_saved = true;
  }
}

/**
 * 鼠标按键回调函数
 */
void MouseCallback(int button, int state, int x, int y) {
  if (state == GLUT_DOWN) {
    g_mouse_button = button;
    g_mouse_x = x;
    g_mouse_y = y;
  } else {
    g_mouse_button = -1;
  }
  
  // 鼠标滚轮（在某些GLUT实现中，button可能是3和4）
  if (button == 3 || button == 4) {  // 滚轮向上/向下
    double zoom_factor = (button == 3) ? 0.9 : 1.1;
    g_camera_distance *= zoom_factor;
    if (g_camera_distance < g_camera_distance_min) {
      g_camera_distance = g_camera_distance_min;
    }
    if (g_camera_distance > g_camera_distance_max) {
      g_camera_distance = g_camera_distance_max;
    }
    glutPostRedisplay();
  }
}

/**
 * 鼠标移动回调函数
 */
void MotionCallback(int x, int y) {
  if (g_mouse_button == GLUT_LEFT_BUTTON) {
    // 左键拖动：旋转视角
    int dx = x - g_mouse_x;
    int dy = y - g_mouse_y;
    
    g_camera_angle_x += dx * 0.01;
    g_camera_angle_y += dy * 0.01;
    
    // 限制垂直角度，避免翻转
    if (g_camera_angle_y > M_PI / 2 - 0.1) {
      g_camera_angle_y = M_PI / 2 - 0.1;
    }
    if (g_camera_angle_y < -M_PI / 2 + 0.1) {
      g_camera_angle_y = -M_PI / 2 + 0.1;
    }
    
    g_mouse_x = x;
    g_mouse_y = y;
    
    glutPostRedisplay();
  } else if (g_mouse_button == GLUT_RIGHT_BUTTON) {
    // 右键拖动：平移视角原点
    int dx = x - g_mouse_x;
    int dy = y - g_mouse_y;
    
    // 计算相机的方向向量
    double camera_dir_x = cos(g_camera_angle_y) * cos(g_camera_angle_x);
    double camera_dir_y = cos(g_camera_angle_y) * sin(g_camera_angle_x);
    double camera_dir_z = sin(g_camera_angle_y);
    
    // 计算相机的右方向（水平方向）
    double right_x = -sin(g_camera_angle_x);
    double right_y = cos(g_camera_angle_x);
    double right_z = 0.0;
    
    // 计算相机的上方向（垂直方向，在相机平面内）
    // 上方向 = 右方向 × 相机方向
    double up_x = right_y * camera_dir_z - right_z * camera_dir_y;
    double up_y = right_z * camera_dir_x - right_x * camera_dir_z;
    double up_z = right_x * camera_dir_y - right_y * camera_dir_x;
    
    // 归一化
    double right_len = sqrt(right_x * right_x + right_y * right_y + right_z * right_z);
    double up_len = sqrt(up_x * up_x + up_y * up_y + up_z * up_z);
    if (right_len > 1e-6) {
      right_x /= right_len;
      right_y /= right_len;
      right_z /= right_len;
    }
    if (up_len > 1e-6) {
      up_x /= up_len;
      up_y /= up_len;
      up_z /= up_len;
    }
    
    // 根据鼠标移动距离和相机距离计算平移量
    // 平移速度与相机距离成正比，这样缩放后平移感觉更自然
    double pan_speed = g_camera_distance * 0.001;
    
    // 计算平移向量（屏幕右方向对应世界右方向，屏幕上方向对应世界上方向）
    // 注意：屏幕坐标系中dy向下为正，所以需要取反以匹配直觉（向上拖动时视角原点向上移动）
    double pan_x = -dx * pan_speed * right_x - dy * pan_speed * up_x;
    double pan_y = -dx * pan_speed * right_y - dy * pan_speed * up_y;
    double pan_z = -dx * pan_speed * right_z - dy * pan_speed * up_z;
    
    // 更新视角原点
    g_camera_target[0] += pan_x;
    g_camera_target[1] += pan_y;
    g_camera_target[2] += pan_z;
    
    g_mouse_x = x;
    g_mouse_y = y;
    
    glutPostRedisplay();
  }
}

/**
 * 键盘回调函数
 */
void KeyboardCallback(unsigned char key, int x, int y) {
  switch (key) {
    case 'q':
    case 'Q':
    case 27:  // ESC键
      exit(0);
      break;
    case 'r':
    case 'R':
      // 重置视角
      g_camera_angle_x = 0.0;
      g_camera_angle_y = 0.5;
      g_camera_distance = g_robot_max_size * 2.0;
      g_camera_target = g_robot_center;  // 重置视角原点到机器人中心
      glutPostRedisplay();
      break;
    case '+':
    case '=':
      // 放大
      g_camera_distance *= 0.9;
      if (g_camera_distance < g_camera_distance_min) {
        g_camera_distance = g_camera_distance_min;
      }
      glutPostRedisplay();
      break;
    case '-':
    case '_':
      // 缩小
      g_camera_distance *= 1.1;
      if (g_camera_distance > g_camera_distance_max) {
        g_camera_distance = g_camera_distance_max;
      }
      glutPostRedisplay();
      break;
    case 'p':
    case 'P':
      // 切换显示原始点云
      g_show_raw_point_cloud = !g_show_raw_point_cloud;
      if (g_show_raw_point_cloud) {
        std::cout << "已启用原始点云显示 (按P键切换)" << std::endl;
      } else {
        std::cout << "已禁用原始点云显示 (按P键切换)" << std::endl;
      }
      glutPostRedisplay();
      break;
    case 'o':
    case 'O':
      // 切换显示八叉树/BVH
      g_show_octree = !g_show_octree;
      if (g_show_octree) {
        std::cout << "已启用八叉树/BVH显示 (按O键切换)" << std::endl;
      } else {
        std::cout << "已禁用八叉树/BVH显示 (按O键切换)" << std::endl;
      }
      glutPostRedisplay();
      break;
    case 'm':
    case 'M':
      // 切换显示机器人mesh
      g_show_robot_mesh = !g_show_robot_mesh;
      if (g_show_robot_mesh) {
        std::cout << "已启用机器人mesh显示 (按M键切换)" << std::endl;
      } else {
        std::cout << "已禁用机器人mesh显示 (按M键切换)" << std::endl;
      }
      glutPostRedisplay();
      break;
  }
}

/**
 * 窗口大小改变回调函数
 */
void ReshapeCallback(int width, int height) {
  g_window_width = width;
  g_window_height = height;
  glViewport(0, 0, width, height);
  glutPostRedisplay();
}

/**
 * 交互式可视化机器人（窗口保持打开，可用鼠标控制）
 */
void ShowInteractiveRobotVisualization(
    const std::map<std::string, std::vector<std::shared_ptr<fcl::CollisionObjectd>>>& link_collision_objects,
    const std::shared_ptr<fcl::CollisionObjectd>& point_cloud_collision_object,
    const std::string& save_image_path = "",
    int window_width = 1920,
    int window_height = 1080,
    const std::vector<fcl::Vector3d>* raw_point_cloud = nullptr) {
  
  // 保存机器人数据到全局变量
  g_link_collision_objects = link_collision_objects;
  g_point_cloud_collision_object = point_cloud_collision_object;
  g_save_image_path = save_image_path;
  g_image_saved = false;
  
  // 保存原始点云数据（如果提供）
  if (raw_point_cloud) {
    g_raw_point_cloud = *raw_point_cloud;
  } else {
    g_raw_point_cloud.clear();
  }
  
  // 计算机器人边界框（包含点云碰撞对象）
  fcl::Vector3d min_bound, max_bound;
  ComputeRobotBounds(link_collision_objects, point_cloud_collision_object, min_bound, max_bound);
  
  // 计算中心点和尺寸
  g_robot_center = (min_bound + max_bound) * 0.5;
  fcl::Vector3d size = max_bound - min_bound;
  g_robot_max_size = std::max({size[0], size[1], size[2]});
  if (g_robot_max_size < 0.1) {
    g_robot_max_size = 1.0;
  }
  
  // 初始化视角原点为机器人中心
  g_camera_target = g_robot_center;
  
  // 调试输出（只在第一次计算时输出）
  static bool first_bounds_calc = true;
  if (first_bounds_calc) {
    std::cout << "调试: 机器人边界框 - min: [" << min_bound[0] << ", " << min_bound[1] << ", " << min_bound[2] << "]" << std::endl;
    std::cout << "调试: 机器人边界框 - max: [" << max_bound[0] << ", " << max_bound[1] << ", " << max_bound[2] << "]" << std::endl;
    std::cout << "调试: 机器人中心: [" << g_robot_center[0] << ", " << g_robot_center[1] << ", " << g_robot_center[2] << "]" << std::endl;
    std::cout << "调试: 机器人最大尺寸: " << g_robot_max_size << std::endl;
    first_bounds_calc = false;
  }
  
  // 初始化相机距离
  g_camera_distance = g_robot_max_size * 2.0;
  g_camera_distance_min = g_robot_max_size * 0.1;
  g_camera_distance_max = g_robot_max_size * 10.0;
  
  // 初始化OpenGL（只初始化一次）
  static bool glut_initialized = false;
  if (!glut_initialized) {
    int argc = 1;
    char* argv[] = {(char*)"self_collision_check"};
    glutInit(&argc, argv);
    glut_initialized = true;
  }
  
  glutInitDisplayMode(GLUT_RGB | GLUT_DEPTH | GLUT_DOUBLE);
  glutInitWindowSize(window_width, window_height);
  glutInitWindowPosition(100, 100);
  
  std::string window_title = "Robot Visualization - 左键拖动旋转视角，右键拖动平移视角原点，滚轮缩放，Q/ESC退出，R重置视角";
  if (!g_raw_point_cloud.empty()) {
    window_title += "，P切换点云显示";
  }
  int window_id = glutCreateWindow(window_title.c_str());
  
  if (window_id == 0) {
    std::cerr << "错误: 无法创建GLUT窗口" << std::endl;
    return;
  }
  
  glEnable(GL_DEPTH_TEST);
  glClearColor(1.0, 1.0, 1.0, 1.0);  // 白色背景
  
  // 注册回调函数
  glutDisplayFunc(DisplayCallback);
  glutMouseFunc(MouseCallback);
  glutMotionFunc(MotionCallback);
  glutKeyboardFunc(KeyboardCallback);
  glutReshapeFunc(ReshapeCallback);
  
  g_window_width = window_width;
  g_window_height = window_height;
  
  std::cout << "\n=== 交互式可视化窗口已打开 ===" << std::endl;
  if (!save_image_path.empty()) {
    std::cout << "注意: 窗口打开后将自动保存图片到: " << save_image_path << std::endl;
  }
  std::cout << "操作说明:" << std::endl;
  std::cout << "  - 鼠标左键拖动: 旋转视角" << std::endl;
  std::cout << "  - 鼠标右键拖动: 平移视角原点（拖动视角中心点）" << std::endl;
  std::cout << "  - 鼠标滚轮: 缩放" << std::endl;
  std::cout << "  - +/- 键: 缩放" << std::endl;
  std::cout << "  - R 键: 重置视角（包括视角原点）" << std::endl;
  if (!g_raw_point_cloud.empty()) {
    std::cout << "  - P 键: 切换显示原始点云 (当前: " << (g_show_raw_point_cloud ? "显示" : "隐藏") << ")" << std::endl;
  }
  if (g_point_cloud_collision_object) {
    std::cout << "  - O 键: 切换显示八叉树/BVH (当前: " << (g_show_octree ? "显示" : "隐藏") << ")" << std::endl;
  }
  std::cout << "  - M 键: 切换显示机器人mesh (当前: " << (g_show_robot_mesh ? "显示" : "隐藏") << ")" << std::endl;
  std::cout << "  - Q/ESC 键: 退出" << std::endl;
  std::cout << "==============================\n" << std::endl;
  
  // 确保窗口可见
  glutSetWindow(window_id);
  
  // 触发第一次显示（这样可以在显示后保存图片）
  glutPostRedisplay();
  
  // 进入主循环，保持窗口打开（这是一个阻塞调用，直到窗口关闭）
  glutMainLoop();
}

#endif  // ENABLE_VISUALIZATION

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "用法: " << argv[0] << " <URDF文件路径> [关节角度1] [关节角度2] ... [选项]" << std::endl;
    std::cerr << "示例: " << argv[0] << " ../test_urdf_parser/assets/RML63_6FI.urdf 0.5 0.3" << std::endl;
    std::cerr << "示例: " << argv[0] << " ../test_urdf_parser/assets/RML63_6FI.urdf 0.5 0.3 --point-cloud env.ply" << std::endl;
    std::cerr << "示例: " << argv[0] << " ../test_urdf_parser/assets/RML63_6FI.urdf 0.5 0.3 --save-image robot_pose.png" << std::endl;
    std::cerr << "示例: " << argv[0] << " ../test_urdf_parser/assets/RML63_6FI.urdf 0.5 0.3 --show" << std::endl;
    std::cerr << "示例: " << argv[0] << " ../test_urdf_parser/assets/RML63_6FI.urdf 0.5 0.3 --attach-tool tool.stl link6 tool1 0 0 0.1 0 0 0" << std::endl;
    std::cerr << "注意: 关节角度以弧度为单位。如果不提供关节角度，将使用零位配置。" << std::endl;
    std::cerr << "选项:" << std::endl;
    std::cerr << "  --attach-tool <mesh_file> <link_name> <tool_name> [x y z roll pitch yaw]" << std::endl;
    std::cerr << "                        : 附加工具mesh到指定link（支持STL格式）" << std::endl;
    std::cerr << "                          如果tool_name已存在，会先删除旧工具" << std::endl;
    std::cerr << "                          位置和旋转参数可选，默认均为0（单位：米和弧度）" << std::endl;
#ifdef ENABLE_VISUALIZATION
    std::cerr << "  --point-cloud <文件> : 加载点云文件（支持PLY和XYZ格式）用于环境碰撞检测" << std::endl;
    std::cerr << "  --save-image <文件>  : 保存机器人的3D可视化图片（需要OpenGL支持）" << std::endl;
    std::cerr << "  --show / --interactive: 显示交互式可视化窗口（可用鼠标控制视角）" << std::endl;
    std::cerr << "                        如果使用 --save-image，保存后会自动显示交互式窗口" << std::endl;
#endif
    return EXIT_FAILURE;
  }

  // 解析命令行参数
  std::string urdf_path;
  std::string point_cloud_path;
  std::string output_image_path;
  bool show_interactive = false;
  
  // 工具附加参数
  std::string tool_mesh_path;
  std::string tool_attach_link_name;
  std::string tool_name;
  double tool_x = 0.0, tool_y = 0.0, tool_z = 0.0;  // 位置
  double tool_roll = 0.0, tool_pitch = 0.0, tool_yaw = 0.0;  // 旋转（RPY，弧度）
  
  int joint_arg_start = 2;
  int joint_arg_end = argc;
  
  // 先找出第一个选项的位置，确定关节参数的范围
  for (int i = 2; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--point-cloud" || arg == "-p" || 
        arg == "--save-image" || arg == "-o" ||
        arg == "--show" || arg == "--interactive" || arg == "-s" ||
        arg == "--attach-tool" || arg == "-t") {
      joint_arg_end = i;
      break;
    }
  }
  
  // 现在解析选项
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--point-cloud" || arg == "-p") {
      if (i + 1 < argc) {
        point_cloud_path = argv[i + 1];
        i++;  // 跳过下一个参数（文件路径）
      } else {
        std::cerr << "错误: --point-cloud 选项需要指定点云文件路径" << std::endl;
        return EXIT_FAILURE;
      }
    } else if (arg == "--save-image" || arg == "-o") {
      if (i + 1 < argc) {
        output_image_path = argv[i + 1];
        i++;  // 跳过下一个参数（文件路径）
      } else {
        std::cerr << "错误: --save-image 选项需要指定输出文件路径" << std::endl;
        return EXIT_FAILURE;
      }
    } else if (arg == "--show" || arg == "--interactive" || arg == "-s") {
      show_interactive = true;
    } else if (arg == "--attach-tool" || arg == "-t") {
      // 格式: --attach-tool <mesh_file> <link_name> <tool_name> [x y z roll pitch yaw]
      if (i + 3 < argc) {
        tool_mesh_path = argv[i + 1];
        tool_attach_link_name = argv[i + 2];
        tool_name = argv[i + 3];
        i += 3;  // 跳过已解析的参数
        
        // 可选：相对变换参数（位置和旋转）
        // 检查是否有足够的参数（需要6个：x y z roll pitch yaw）
        if (i + 6 < argc) {
          // 检查下一个参数是否是另一个选项（以--或-开头）
          std::string next_arg = argv[i + 1];
          if (next_arg.find("--") != 0 && next_arg.find("-") != 0) {
            try {
              tool_x = std::stod(argv[i + 1]);
              tool_y = std::stod(argv[i + 2]);
              tool_z = std::stod(argv[i + 3]);
              tool_roll = std::stod(argv[i + 4]);
              tool_pitch = std::stod(argv[i + 5]);
              tool_yaw = std::stod(argv[i + 6]);
              i += 6;  // 跳过变换参数
            } catch (const std::exception& e) {
              std::cerr << "警告: 无法解析工具变换参数，使用默认值 (0,0,0,0,0,0): " << e.what() << std::endl;
            }
          }
        }
      } else {
        std::cerr << "错误: --attach-tool 选项需要至少3个参数: <mesh_file> <link_name> <tool_name> [x y z roll pitch yaw]" << std::endl;
        return EXIT_FAILURE;
      }
    }
  }
  
  urdf_path = argv[1];
  
  try {
    // ========== 第一步: 解析URDF文件 ==========
    std::cout << "=== 步骤 1: 解析URDF文件 ===" << std::endl;
    std::cout << "读取URDF文件: " << urdf_path << std::endl;
    
    const std::string urdf_xml = ReadFileToString(urdf_path);
    auto urdf_model = urdf::UrdfModel::fromUrdfStr(urdf_xml);
    
    if (!urdf_model) {
      std::cerr << "错误: 解析 URDF 失败。" << std::endl;
      return EXIT_FAILURE;
    }

    std::cout << "成功解析URDF!" << std::endl;
    std::cout << "机器人名称: " << urdf_model->getName() << std::endl;
    std::cout << "链接数量: " << urdf_model->link_map.size() << std::endl;
    std::cout << "关节数量: " << urdf_model->joint_map.size() << std::endl;

    // ========== 第二步: 构建RBDL模型 ==========
    std::cout << "\n=== 步骤 2: 构建RBDL模型 ===" << std::endl;
    
    rbdl_check_api_version(RBDL_API_VERSION);
    
    Model rbdl_model;
    
    try {
      BuildRBDLModelFromURDF(rbdl_model, urdf_model, false);
      std::cout << "成功构建RBDL模型!" << std::endl;
    } catch (const std::exception& e) {
      std::cerr << "错误: 构建RBDL模型失败: " << e.what() << std::endl;
      return EXIT_FAILURE;
    }
    
    std::cout << "自由度 (q_size): " << rbdl_model.q_size << std::endl;

    // ========== 第三步: 设置关节角度 ==========
    std::cout << "\n=== 步骤 3: 设置关节角度 ===" << std::endl;
    
    VectorNd Q = VectorNd::Zero(rbdl_model.q_size);
    
    int num_joints_from_args = joint_arg_end - joint_arg_start;
    if (num_joints_from_args > 0) {
      int num_joints_to_set = std::min(num_joints_from_args, static_cast<int>(rbdl_model.q_size));
      std::cout << "设置 " << num_joints_to_set << " 个关节角度:" << std::endl;
      
      for (int i = 0; i < num_joints_to_set; ++i) {
        try {
          Q[i] = std::stod(argv[joint_arg_start + i]);
          std::cout << "  Q[" << i << "] = " << Q[i] << " rad (" 
                    << Q[i] * 180.0 / M_PI << " deg)" << std::endl;
        } catch (const std::exception& e) {
          std::cerr << "错误: 无法解析关节角度参数 '" << argv[joint_arg_start + i] 
                    << "': " << e.what() << std::endl;
          std::cerr << "提示: 关节角度必须是数字（以弧度为单位）" << std::endl;
          return EXIT_FAILURE;
        }
      }
    } else {
      std::cout << "未提供关节角度，使用零位配置 (所有关节角度为0)。" << std::endl;
    }

    // ========== 第四步: 计算正向运动学 ==========
    std::cout << "\n=== 步骤 4: 计算正向运动学 (FK) ===" << std::endl;
    
    UpdateKinematicsCustom(rbdl_model, &Q, nullptr, nullptr);
    
    // 存储每个link的位姿
    std::map<std::string, std::pair<Vector3d, Matrix3d>> link_poses;
    
    // 首先处理根链接，根链接在base坐标系中的位姿是单位变换
    // 注意：RBDL中body_id=0是固定的"ROOT" body，真正的根链接是body_id=1
    // 但我们直接使用URDF的根链接名称来获取
    auto urdf_root_link = urdf_model->getRoot();
    if (urdf_root_link) {
      std::string root_link_name = urdf_root_link->name;
      // 尝试从RBDL获取根链接的body_id（因为0是固定的ROOT）
      unsigned int root_body_id = rbdl_model.GetBodyId(root_link_name.c_str());
      if (root_body_id != std::numeric_limits<unsigned int>::max()) {
        // 根链接在base坐标系中的位姿：位置为0，旋转为单位矩阵
        link_poses[root_link_name] = std::make_pair(Vector3d::Zero(), Matrix3d::Identity());
        std::cout << "添加根链接位姿: " << root_link_name << " (body_id = " << root_body_id << ")" << std::endl;
      } else {
        std::cout << "警告: 在RBDL模型中未找到根链接: " << root_link_name << std::endl;
      }
    } else {
      std::cout << "警告: URDF模型中没有根链接" << std::endl;
    }
    
    // 处理其他链接（从body_id = 1开始）
    for (unsigned int body_id = 1; body_id < rbdl_model.mBodies.size(); ++body_id) {
      std::string body_name = "";
      for (const auto& [name, id] : rbdl_model.mBodyNameMap) {
        if (id == body_id) {
          body_name = name;
          break;
        }
      }
      
      if (body_name.empty()) {
        continue;
      }
      
      Vector3d link_origin_in_base = Vector3d::Zero();
      Vector3d link_position = CalcBodyToBaseCoordinates(
          rbdl_model, Q, body_id, link_origin_in_base, false);
      
      // 关键！！！！  RBDL的CalcBodyWorldOrientation返回的是从link到base的旋转矩阵，或者说是base在link坐标系下的表示，这里需要转置一下。
      Matrix3d link_orientation = CalcBodyWorldOrientation(
          rbdl_model, Q, body_id, false).transpose();
      
      link_poses[body_name] = std::make_pair(link_position, link_orientation);
    }
    
    std::cout << "计算了 " << link_poses.size() << " 个链接的位姿（包括根链接）" << std::endl;

    // ========== 第五步: 构建碰撞几何体 ==========
    std::cout << "\n=== 步骤 5: 构建碰撞几何体 ===" << std::endl;
    
    // 存储每个link的碰撞对象
    std::map<std::string, std::vector<std::shared_ptr<fcl::CollisionObjectd>>> link_collision_objects;
    
    // 存储工具碰撞对象（工具名称 -> 碰撞对象）
    // 用于快速查找和替换同名工具
    std::map<std::string, std::shared_ptr<fcl::CollisionObjectd>> tool_collision_objects;
    // 工具名称 -> 所属link名称
    std::map<std::string, std::string> tool_to_link_map;
    
    // 构建相邻关系（用于排除相邻关节的碰撞检测）
    std::map<std::string, std::set<std::string>> adjacent_links;
    
    for (const auto& [joint_name, joint] : urdf_model->joint_map) {
      if (joint->parent_link_name != joint->child_link_name) {
        adjacent_links[joint->parent_link_name].insert(joint->child_link_name);
        adjacent_links[joint->child_link_name].insert(joint->parent_link_name);
      }
    }
    
    for (const auto& [link_name, link] : urdf_model->link_map) {
      if (link_poses.find(link_name) == link_poses.end()) {
        std::cout << "跳过链接 " << link_name << " (没有位姿)" << std::endl;
        continue;  // 跳过没有位姿的link
      }
      
      // 获取link的位姿
      const auto& [link_position, link_orientation] = link_poses[link_name];
      fcl::Transform3d link_tf = ConvertRBDLPoseToFCL(link_position, link_orientation);
      
      // 处理该link的所有碰撞几何体
      if (link->collisions.empty()) {
        std::cout << "链接 " << link_name << " 没有碰撞几何体" << std::endl;
      } else {
        std::cout << "处理链接 " << link_name << " 的 " << link->collisions.size() << " 个碰撞几何体" << std::endl;
      }
      
      for (const auto& collision : link->collisions) {
        if (!collision->geometry.has_value()) {
          std::cout << "  跳过碰撞几何体 (没有geometry)" << std::endl;
          continue;
        }
        
        auto fcl_geom = ConvertURDFGeometryToFCL(collision->geometry.value(), urdf_path);
        if (!fcl_geom) {
          std::cout << "  警告: 链接 " << link_name << " 的碰撞几何体转换失败" << std::endl;
          continue;
        }
        
        // 计算碰撞几何体相对于link的变换
        fcl::Transform3d collision_local_tf = ConvertURDFTransformToFCL(collision->origin);
        
        // 组合变换：link位姿 * 碰撞几何体局部变换
        fcl::Transform3d collision_global_tf = link_tf * collision_local_tf;


        // 创建碰撞对象
        auto collision_obj = std::make_shared<fcl::CollisionObjectd>(fcl_geom, collision_global_tf);
        link_collision_objects[link_name].push_back(collision_obj);
        std::cout << "  成功创建碰撞对象" << std::endl;
      }
      
      if (link_collision_objects[link_name].empty()) {
        std::cout << "警告: 链接 " << link_name << " 最终没有有效的碰撞对象" << std::endl;
      }
    }
    
    std::cout << "构建了 " << link_collision_objects.size() << " 个链接的碰撞对象" << std::endl;
    for (const auto& [link_name, objects] : link_collision_objects) {
      std::cout << "  - " << link_name << ": " << objects.size() << " 个碰撞对象" << std::endl;
    }

    // ========== 第六步: 附加末端工具（如果提供） ==========
    if (!tool_mesh_path.empty() && !tool_attach_link_name.empty() && !tool_name.empty()) {
      std::cout << "\n=== 步骤 6: 附加末端工具 ===" << std::endl;
      std::cout << "工具mesh文件: " << tool_mesh_path << std::endl;
      std::cout << "附加到link: " << tool_attach_link_name << std::endl;
      std::cout << "工具名称: " << tool_name << std::endl;
      std::cout << "相对位置: [" << tool_x << ", " << tool_y << ", " << tool_z << "]" << std::endl;
      std::cout << "相对旋转 (RPY): [" << tool_roll << ", " << tool_pitch << ", " << tool_yaw << "] rad" << std::endl;
      
      // 检查要附加的link是否存在
      if (link_poses.find(tool_attach_link_name) == link_poses.end()) {
        std::cerr << "错误: 找不到link '" << tool_attach_link_name << "'，无法附加工具" << std::endl;
        return EXIT_FAILURE;
      }
      
      // 如果工具名称已存在，先删除旧的工具
      if (link_collision_objects.find(tool_name) != link_collision_objects.end()) {
        std::cout << "警告: 工具名称 '" << tool_name << "' 已存在，删除旧工具..." << std::endl;
        std::string old_parent_link = tool_to_link_map[tool_name];
        
        // 从link_collision_objects中删除旧工具（工具是独立的link）
        link_collision_objects.erase(tool_name);
        
        // 从adjacent_links中删除旧工具的相邻关系
        if (adjacent_links.find(tool_name) != adjacent_links.end()) {
          // 从父link的相邻列表中删除工具
          if (adjacent_links.find(old_parent_link) != adjacent_links.end()) {
            adjacent_links[old_parent_link].erase(tool_name);
          }
          // 删除工具的相邻列表
          adjacent_links.erase(tool_name);
        }
        
        // 从工具map中删除
        tool_collision_objects.erase(tool_name);
        tool_to_link_map.erase(tool_name);
        
        std::cout << "已删除旧工具 '" << tool_name << "'" << std::endl;
      }
      
      // 加载工具mesh文件
      urdf::Vector3 scale(1.0, 1.0, 1.0);  // 工具mesh不使用缩放
      auto tool_bvh_model = CreateBVHModelFromSTL(tool_mesh_path, scale);
      
      if (!tool_bvh_model || tool_bvh_model->num_tris == 0) {
        std::cerr << "错误: 无法加载工具mesh文件: " << tool_mesh_path << std::endl;
        return EXIT_FAILURE;
      }
      
      std::cout << "成功加载工具mesh: " << tool_mesh_path 
                << " (顶点数: " << tool_bvh_model->num_vertices
                << ", 三角形数: " << tool_bvh_model->num_tris << ")" << std::endl;
      
      // 获取link的位姿
      const auto& [link_position, link_orientation] = link_poses[tool_attach_link_name];
      fcl::Transform3d link_tf = ConvertRBDLPoseToFCL(link_position, link_orientation);
      
      // 构建工具相对于link的变换
      fcl::Vector3d tool_translation(tool_x, tool_y, tool_z);
      
      // 创建旋转矩阵（RPY顺序：先绕Z轴旋转yaw，再绕Y轴旋转pitch，最后绕X轴旋转roll）
      Eigen::Matrix3d tool_rotation;
      tool_rotation = Eigen::AngleAxisd(tool_yaw, Eigen::Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(tool_pitch, Eigen::Vector3d::UnitY()) *
                     Eigen::AngleAxisd(tool_roll, Eigen::Vector3d::UnitX());
      
      fcl::Transform3d tool_local_tf;
      tool_local_tf.linear() = tool_rotation;
      tool_local_tf.translation() = tool_translation;
      
      // 组合变换：link位姿 * 工具局部变换
      fcl::Transform3d tool_global_tf = link_tf * tool_local_tf;
      
      // 创建工具碰撞对象
      auto tool_geom = std::shared_ptr<fcl::CollisionGeometryd>(tool_bvh_model);
      auto tool_collision_obj = std::make_shared<fcl::CollisionObjectd>(tool_geom, tool_global_tf);
      
      // 将工具作为独立的link添加到link_collision_objects
      // 工具被视为一个新的link，其父link是tool_attach_link_name
      link_collision_objects[tool_name].push_back(tool_collision_obj);
      
      // 更新adjacent_links，将工具和父link标记为相邻
      // 这样工具和父link之间不会进行碰撞检测
      adjacent_links[tool_attach_link_name].insert(tool_name);
      adjacent_links[tool_name].insert(tool_attach_link_name);
      
      // 保存工具信息
      tool_collision_objects[tool_name] = tool_collision_obj;
      tool_to_link_map[tool_name] = tool_attach_link_name;
      
      std::cout << "成功附加工具 '" << tool_name << "' 到link '" << tool_attach_link_name << "'" << std::endl;
      std::cout << "工具全局位置: [" 
                << tool_global_tf.translation()[0] << ", "
                << tool_global_tf.translation()[1] << ", "
                << tool_global_tf.translation()[2] << "]" << std::endl;
      std::cout << "注意: 工具被视为独立的link，父link是 '" << tool_attach_link_name << "'" << std::endl;
      std::cout << "      工具和父link之间不会进行碰撞检测，但会与其他link进行碰撞检测" << std::endl;
    }

    // ========== 第七步: 加载点云数据（如果提供） ==========
    std::vector<fcl::Vector3d> point_cloud;
    std::shared_ptr<fcl::CollisionObjectd> point_cloud_collision_object;
    
    if (!point_cloud_path.empty()) {
      std::cout << "\n=== 步骤 7: 加载点云数据 ===" << std::endl;
      std::cout << "点云文件路径: " << point_cloud_path << std::endl;
      
      if (!LoadPointCloudFile(point_cloud_path, point_cloud)) {
        std::cerr << "错误: 无法加载点云文件: " << point_cloud_path << std::endl;
        return EXIT_FAILURE;
      }
      
      std::cout << "成功加载点云，包含 " << point_cloud.size() << " 个点" << std::endl;
      
      // 验证点云数据有效性
      int valid_points = 0;
      fcl::Vector3d min_pt(std::numeric_limits<double>::max(), 
                           std::numeric_limits<double>::max(), 
                           std::numeric_limits<double>::max());
      fcl::Vector3d max_pt(std::numeric_limits<double>::lowest(), 
                           std::numeric_limits<double>::lowest(), 
                           std::numeric_limits<double>::lowest());
      
      for (const auto& pt : point_cloud) {
        if (std::isfinite(pt[0]) && std::isfinite(pt[1]) && std::isfinite(pt[2]) &&
            !std::isnan(pt[0]) && !std::isnan(pt[1]) && !std::isnan(pt[2])) {
          valid_points++;
          min_pt = min_pt.cwiseMin(pt);
          max_pt = max_pt.cwiseMax(pt);
        }
      }
      
      std::cout << "有效点数量: " << valid_points << " / " << point_cloud.size() << std::endl;
      if (valid_points > 0) {
        std::cout << "点云范围: [" 
                  << min_pt[0] << ", " << min_pt[1] << ", " << min_pt[2] << "] 到 ["
                  << max_pt[0] << ", " << max_pt[1] << ", " << max_pt[2] << "]" << std::endl;
        
        // 保存点云的实际范围到全局变量（用于边界框计算）
        g_point_cloud_min = min_pt;
        g_point_cloud_max = max_pt;
        g_has_point_cloud_bounds = true;
      }
      
      if (valid_points == 0) {
        std::cerr << "错误: 点云中没有有效的点" << std::endl;
        return EXIT_FAILURE;
      }
      
      // 创建点云的碰撞几何体
      // 优先使用八叉树（更适合点云），如果不支持则使用BVH
      fcl::Transform3d point_cloud_tf = fcl::Transform3d::Identity();
      
#ifdef FCL_HAVE_OCTOMAP
      // 使用八叉树表示点云（推荐方法）
      // 八叉树更适合点云的原因：
      // 1. 点云通常是稀疏的，八叉树可以高效地表示空间占用
      // 2. 支持多分辨率表示，可以根据需要调整精度
      // 3. 对于大量点云，八叉树的内存效率更高
      // 4. 更适合动态更新和空间查询
      double octree_resolution = 0.005;  // 八叉树分辨率（米），可以根据点云密度调整
      auto point_cloud_octree = CreateOctreeFromPointCloud(point_cloud, octree_resolution);
      
      if (point_cloud_octree) {
        point_cloud_collision_object = std::make_shared<fcl::CollisionObjectd>(
            std::shared_ptr<fcl::CollisionGeometryd>(point_cloud_octree), point_cloud_tf);
        std::cout << "成功创建点云碰撞对象（使用八叉树，分辨率: " << octree_resolution << " m）" << std::endl;
      } else {
        std::cerr << "警告: 无法创建点云八叉树碰撞对象，尝试使用BVH..." << std::endl;
        // 回退到BVH
        double point_radius = 0.01;  // 每个点的碰撞半径（米）
        auto point_cloud_bvh = CreateBVHModelFromPointCloud(point_cloud, point_radius);
        
        if (point_cloud_bvh && point_cloud_bvh->num_tris > 0) {
          point_cloud_collision_object = std::make_shared<fcl::CollisionObjectd>(
              std::shared_ptr<fcl::CollisionGeometryd>(point_cloud_bvh), point_cloud_tf);
          std::cout << "成功创建点云碰撞对象（使用BVH，三角形数: " << point_cloud_bvh->num_tris << "）" << std::endl;
        } else {
          std::cerr << "错误: 无法创建点云碰撞对象" << std::endl;
        }
      }
#else
      // FCL不支持octomap，使用BVH模型（备选方案）
      // 注意：对于大量点云，BVH可能内存占用较大，建议考虑下采样
      std::cout << "注意: FCL未启用octomap支持，使用BVH模型表示点云（性能可能不如八叉树）" << std::endl;
      double point_radius = 0.01;  // 每个点的碰撞半径（米）
      auto point_cloud_bvh = CreateBVHModelFromPointCloud(point_cloud, point_radius);
      
      if (point_cloud_bvh && point_cloud_bvh->num_tris > 0) {
        point_cloud_collision_object = std::make_shared<fcl::CollisionObjectd>(
            std::shared_ptr<fcl::CollisionGeometryd>(point_cloud_bvh), point_cloud_tf);
        std::cout << "成功创建点云碰撞对象（使用BVH，三角形数: " << point_cloud_bvh->num_tris << "）" << std::endl;
        std::cout << "提示: 如果点云很大，建议重新编译FCL时启用octomap支持以获得更好的性能" << std::endl;
      } else {
        std::cerr << "错误: 无法创建点云碰撞对象" << std::endl;
      }
#endif
    }

    // ========== 第八步: 执行自碰撞检测 ==========
    std::cout << "\n=== 步骤 8: 执行自碰撞检测 ===" << std::endl;
    
    fcl::CollisionRequestd request;
    request.enable_contact = true;
    request.num_max_contacts = 10;
    
    bool has_self_collision = false;
    int self_collision_count = 0;
    
    // 遍历所有link对
    for (auto it1 = link_collision_objects.begin(); it1 != link_collision_objects.end(); ++it1) {
      const std::string& link1_name = it1->first;
      
      for (auto it2 = std::next(it1); it2 != link_collision_objects.end(); ++it2) {
        const std::string& link2_name = it2->first;
        
        // 跳过相邻链接
        if (adjacent_links[link1_name].count(link2_name) > 0) {
          continue;
        }
        
        // 检测link1和link2的所有碰撞几何体对
        for (const auto& obj1 : it1->second) {
          for (const auto& obj2 : it2->second) {
            fcl::CollisionResultd result;
            fcl::collide(obj1->collisionGeometry().get(), obj1->getTransform(), 
                   obj2->collisionGeometry().get(), obj2->getTransform(), 
                   request, result);
            
            if (result.isCollision()) {
              has_self_collision = true;
              self_collision_count++;
              
              std::cout << "自碰撞检测: " << link1_name << " <-> " << link2_name << std::endl;
              std::cout << "  接触点数量: " << result.numContacts() << std::endl;
              
              if (result.numContacts() > 0) {
                const auto& contact = result.getContact(0);
                std::cout << "  第一个接触点位置: [" 
                          << contact.pos[0] << ", " 
                          << contact.pos[1] << ", " 
                          << contact.pos[2] << "]" << std::endl;
              }
            }
          }
        }
      }
    }
    
    // ========== 第九步: 执行环境碰撞检测（如果提供了点云） ==========
    bool has_env_collision = false;
    int env_collision_count = 0;
    
    if (point_cloud_collision_object) {
      std::cout << "\n=== 步骤 9: 执行环境碰撞检测 ===" << std::endl;
      
      // 检测所有机器人链接与点云的碰撞
      for (const auto& [link_name, objects] : link_collision_objects) {
        for (const auto& robot_obj : objects) {
          fcl::CollisionResultd result;
          fcl::collide(robot_obj->collisionGeometry().get(), robot_obj->getTransform(),
                       point_cloud_collision_object->collisionGeometry().get(), 
                       point_cloud_collision_object->getTransform(),
                       request, result);
          
          if (result.isCollision()) {
            has_env_collision = true;
            env_collision_count++;
            
            std::cout << "环境碰撞检测: " << link_name << " <-> 点云环境" << std::endl;
            std::cout << "  接触点数量: " << result.numContacts() << std::endl;
            
            if (result.numContacts() > 0) {
              const auto& contact = result.getContact(0);
              std::cout << "  第一个接触点位置: [" 
                        << contact.pos[0] << ", " 
                        << contact.pos[1] << ", " 
                        << contact.pos[2] << "]" << std::endl;
            }
          }
        }
      }
    }
    
    // ========== 输出结果 ==========
    std::cout << "\n=== 碰撞检测结果 ===" << std::endl;
    bool has_collision = has_self_collision || has_env_collision;
    
    if (has_self_collision) {
      std::cout << "检测到自碰撞！碰撞对数: " << self_collision_count << std::endl;
    } else {
      std::cout << "未检测到自碰撞。" << std::endl;
    }
    
    if (!point_cloud_path.empty()) {
      if (has_env_collision) {
        std::cout << "检测到环境碰撞！碰撞对数: " << env_collision_count << std::endl;
      } else {
        std::cout << "未检测到环境碰撞。" << std::endl;
      }
    }
    
    // ========== 显示交互式可视化窗口（如果指定了 --show 或 --save-image） ==========
#ifdef ENABLE_VISUALIZATION
    if (show_interactive || !output_image_path.empty()) {
      try {
        // 如果指定了保存图片路径，会在窗口显示后自动保存
        // 传递原始点云数据（如果已加载）
        const std::vector<fcl::Vector3d>* raw_cloud_ptr = point_cloud_path.empty() ? nullptr : &point_cloud;
        ShowInteractiveRobotVisualization(link_collision_objects, point_cloud_collision_object, output_image_path, 1920, 1080, raw_cloud_ptr);
      } catch (const std::exception& e) {
        std::cerr << "警告: 显示交互式可视化失败: " << e.what() << std::endl;
      }
    }
#else
    if (!output_image_path.empty() || show_interactive) {
      std::cerr << "\n警告: 可视化功能未启用（未找到OpenGL/GLUT）。无法显示可视化。" << std::endl;
    }
#endif
    
    return has_collision ? EXIT_FAILURE : EXIT_SUCCESS;
    
  } catch (const std::exception& e) {
    std::cerr << "错误: " << e.what() << std::endl;
    return EXIT_FAILURE;
  }
}

