#include "io/yaml_loader.h"

#include <iostream>
#include <map>
#include <yaml-cpp/yaml.h>

namespace d2d {
namespace io {

namespace {

struct ChipletYamlData {
  std::string name;
  double width = 0.0;
  double height = 0.0;

  struct ModuleData {
    int id = -1;
    std::string name;
    std::string edge = "N";
    double offset_longitudinal = 0.0;
    double offset_normal = 0.0;
    std::string bump_map;
    double pitch_x = 0.0;
    double pitch_y = 0.0;
    double bump_radius = 0.0;
    bool ucie = false;
  };
  std::vector<ModuleData> modules;
};

struct SystemYamlData {
  std::string name;
  int area_width = 0;
  int area_height = 0;

  struct ChipletInstance {
    std::string ref;
    int instance = -1;
    double x = 0.0;
    double y = 0.0;
    std::string orientation = "N";
    double power = 0.0;
    double max_temperature = 370.0;
  };
  std::vector<ChipletInstance> chiplets;

  struct Connection {
    std::string a_inst;
    int a_module_id = -1;
    std::string b_inst;
    int b_module_id = -1;
    std::string matcher;
  };
  std::vector<Connection> connections;
};

db::Orient parseYamlOrientation(const std::string &ori_str) {
  if (ori_str == "N")
    return db::Orient::kN;
  if (ori_str == "E")
    return db::Orient::kE;
  if (ori_str == "S")
    return db::Orient::kS;
  if (ori_str == "W")
    return db::Orient::kW;
  return db::Orient::kN;
}

bool readChipletYaml(const std::string &filename, ChipletYamlData &data) {
  try {
    YAML::Node yaml = YAML::LoadFile(filename);
    if (!yaml["name"]) {
      std::cerr << "[ERROR] Missing 'name' field in chiplet YAML: " << filename
                << std::endl;
      return false;
    }
    data.name = yaml["name"].as<std::string>();
    data.width = yaml["width"] ? yaml["width"].as<double>() : 0.0;
    data.height = yaml["height"] ? yaml["height"].as<double>() : 0.0;

    if (!yaml["modules"]) {
      std::cerr << "[ERROR] Missing 'modules' field in chiplet YAML: "
                << filename << std::endl;
      return false;
    }
    for (const auto &mod_node : yaml["modules"]) {
      ChipletYamlData::ModuleData mod;
      mod.id = mod_node["id"] ? mod_node["id"].as<int>() : -1;
      mod.name = mod_node["name"] ? mod_node["name"].as<std::string>() : "";
      mod.edge = mod_node["edge"] ? mod_node["edge"].as<std::string>() : "N";
      mod.offset_longitudinal =
          mod_node["offset_longitudinal"]
              ? mod_node["offset_longitudinal"].as<double>()
              : 0.0;
      mod.offset_normal =
          mod_node["offset_normal"] ? mod_node["offset_normal"].as<double>()
                                    : 0.0;
      mod.bump_map =
          mod_node["bump_map"] ? mod_node["bump_map"].as<std::string>() : "";
      mod.pitch_x = mod_node["pitch_x"] ? mod_node["pitch_x"].as<double>() : 0.0;
      mod.pitch_y = mod_node["pitch_y"] ? mod_node["pitch_y"].as<double>() : 0.0;
      mod.bump_radius =
          mod_node["bump_radius"] ? mod_node["bump_radius"].as<double>() : 0.0;
      mod.ucie = mod_node["ucie"] ? mod_node["ucie"].as<bool>() : false;
      data.modules.push_back(std::move(mod));
    }
    return true;
  } catch (const std::exception &e) {
    std::cerr << "[ERROR] Failed to parse chiplet YAML " << filename << ": "
              << e.what() << std::endl;
    return false;
  }
}

bool readSystemYaml(const std::string &filename, SystemYamlData &data) {
  try {
    YAML::Node yaml = YAML::LoadFile(filename);
    if (!yaml["name"]) {
      std::cerr << "[ERROR] Missing 'name' field in system YAML: " << filename
                << std::endl;
      return false;
    }
    data.name = yaml["name"].as<std::string>();
    if (yaml["area"]) {
      data.area_width =
          yaml["area"]["width"] ? yaml["area"]["width"].as<int>() : 0;
      data.area_height =
          yaml["area"]["height"] ? yaml["area"]["height"].as<int>() : 0;
    }
    if (yaml["chiplets"]) {
      for (const auto &node : yaml["chiplets"]) {
        SystemYamlData::ChipletInstance inst;
        inst.ref = node["ref"] ? node["ref"].as<std::string>() : "";
        inst.instance = node["instance"] ? node["instance"].as<int>() : -1;
        inst.x = node["x"] ? node["x"].as<double>() : 0.0;
        inst.y = node["y"] ? node["y"].as<double>() : 0.0;
        inst.orientation =
            node["orientation"] ? node["orientation"].as<std::string>() : "N";
        inst.power = node["power"] ? node["power"].as<double>() : 0.0;
        inst.max_temperature =
            node["max_temperature"] ? node["max_temperature"].as<double>()
                                    : 370.0;
        data.chiplets.push_back(std::move(inst));
      }
    }
    if (yaml["connections"]) {
      for (const auto &node : yaml["connections"]) {
        SystemYamlData::Connection conn;
        if (node["a"]) {
          conn.a_inst =
              node["a"]["inst"] ? node["a"]["inst"].as<std::string>() : "";
          conn.a_module_id =
              node["a"]["module_id"] ? node["a"]["module_id"].as<int>() : -1;
        }
        if (node["b"]) {
          conn.b_inst =
              node["b"]["inst"] ? node["b"]["inst"].as<std::string>() : "";
          conn.b_module_id =
              node["b"]["module_id"] ? node["b"]["module_id"].as<int>() : -1;
        }
        conn.matcher =
            node["matcher"] ? node["matcher"].as<std::string>() : "";
        data.connections.push_back(std::move(conn));
      }
    }
    return true;
  } catch (const std::exception &e) {
    std::cerr << "[ERROR] Failed to parse system YAML " << filename << ": "
              << e.what() << std::endl;
    return false;
  }
}

} // namespace

bool loadChipletSystemYaml(db::DesignDB &db,
                           const std::string &system_yaml_path,
                           const std::string &chiplet_yaml_dir) {
  const int microns_to_dbu = static_cast<int>(db.tech.micronsToDBU(1.0));

  SystemYamlData system_data;
  if (!readSystemYaml(system_yaml_path, system_data)) {
    return false;
  }

  std::cout << "[IO] Loaded system YAML: " << system_data.name << " with "
            << system_data.chiplets.size() << " chiplets and "
            << system_data.connections.size() << " connections" << std::endl;

  std::map<std::string, ChipletYamlData> chiplet_defs;
  for (const auto &inst : system_data.chiplets) {
    if (chiplet_defs.find(inst.ref) == chiplet_defs.end()) {
      const std::string chiplet_yaml_path =
          chiplet_yaml_dir + "/" + inst.ref + ".yaml";
      ChipletYamlData chiplet_data;
      if (!readChipletYaml(chiplet_yaml_path, chiplet_data)) {
        std::cerr << "[ERROR] Failed to read chiplet YAML: "
                  << chiplet_yaml_path << std::endl;
        return false;
      }
      chiplet_defs[inst.ref] = std::move(chiplet_data);
    }
  }

  db.chiplets.clear();
  db.connections.clear();

  for (const auto &inst : system_data.chiplets) {
    auto it = chiplet_defs.find(inst.ref);
    if (it == chiplet_defs.end()) {
      continue;
    }
    const ChipletYamlData &cdef = it->second;

    db::ChipletSpec spec;
    spec.ref_name = inst.ref;
    spec.instance_id = inst.instance;
    spec.inst_name = "C" + std::to_string(inst.instance);
    // Preserve exact int truncation semantics for DBU scaling.
    spec.width = static_cast<int>(cdef.width * microns_to_dbu);
    spec.height = static_cast<int>(cdef.height * microns_to_dbu);
    spec.x = static_cast<int>(inst.x * microns_to_dbu);
    spec.y = static_cast<int>(inst.y * microns_to_dbu);
    spec.orient = parseYamlOrientation(inst.orientation);
    spec.power = inst.power;
    spec.max_temperature = inst.max_temperature;

    // Override (or create) associated DEF instance with YAML placement & FIXED status.
    db::Inst &db_inst = db.getOrCreateInst(spec.inst_name, spec.ref_name);
    db_inst.x = spec.x;
    db_inst.y = spec.y;
    db_inst.orient = spec.orient;
    db_inst.fixed = true;

    for (const auto &mod_data : cdef.modules) {
      db::ModuleSpec mod;
      mod.id = mod_data.id;
      mod.name = mod_data.name;
      mod.edge = parseYamlOrientation(mod_data.edge);
      mod.offset_longitudinal =
          static_cast<int>(mod_data.offset_longitudinal * microns_to_dbu);
      mod.offset_normal =
          static_cast<int>(mod_data.offset_normal * microns_to_dbu);
      mod.bump_map = mod_data.bump_map;
      mod.pitch_x = static_cast<int>(mod_data.pitch_x * microns_to_dbu);
      mod.pitch_y = static_cast<int>(mod_data.pitch_y * microns_to_dbu);
      mod.bump_radius = static_cast<int>(mod_data.bump_radius * microns_to_dbu);
      mod.ucie = mod_data.ucie;
      spec.modules.push_back(std::move(mod));
    }

    db.chiplets.push_back(std::move(spec));
  }

  for (const auto &conn : system_data.connections) {
    db::ModuleConnectionSpec c;
    c.chiplet_a_inst = std::stoi(conn.a_inst);
    c.chiplet_a_module_id = conn.a_module_id;
    c.chiplet_b_inst = std::stoi(conn.b_inst);
    c.chiplet_b_module_id = conn.b_module_id;
    c.matcher = conn.matcher;
    db.connections.push_back(std::move(c));
  }

  return true;
}

} // namespace io
} // namespace d2d
