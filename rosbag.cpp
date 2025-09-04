#include <iostream>
#include <fstream>
#include <sstream>
#include <future>
#include <memory>
#include <string>
#include <vector>
#include <iomanip>
#include <regex>
#include <cmath>
#include "writer/writer.h"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/time.hpp"
#include "rcutils/time.h"
#include "include/sqlite3.h"
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <set>
#include <map>
#include <list>
#include <math.h>
#include <thread>
#include <chrono>
#include <numeric>
#include "adebug_parser.h"
#pragma comment(lib, "adebug_parser")
#ifdef _WIN32
# include <direct.h>
# include <Windows.h>
#endif


#define CONVERTER_TOOL_VERSION    "V1.1.2"
#define HEADER "ROS"
#define VW_PZ_MAX_NUMBER 9
#define TF_WRITE_NUMBER 10

static int map_or_num = TF_WRITE_NUMBER;
static writer seq_writer;
static std::string bag_name;
static std::string output_path;
static std::string input_path;
static std::map<std::string, bool> file_type = { {"debug", false}, {"rosbag", false}, {"txt", false} };
static int load_symbol_counter = 0;
static char load_symbol[3] = { '/', '-', '\\' };
static bool log_file_write = false;
static std::ofstream ofs;
static uint32_t first_ms = 0;
static uint32_t last_ms = 0;
static clean_region_t clean_region;
static robot_pos_flag_t dock_startup_pose;
static robot_pos_flag_t dock_ahead_pose;
static robot_pos_t fusion_pose, eslam_pose;
static grid_data_debug_t grid_map_d;
static grid_data_rosbag_t grid_map_t;
static nav_msgs::msg::Path way_point_path;
static std_msgs::msg::String logData;
static int virtual_wall_number = 0;
static int penalty_zone_number = 0;
static std::vector<vw_pz_t> virtual_wall_list;
static std::vector<vw_pz_t> penalty_zone_list;
static int line_laser_id = 0;
static int errnum = 0;
static int total = 0;
static std::map<std::string, int>channerl_err;
static std::map<std::string, int>channerl_num;
static std::map<std::string, double>channerl_error_rates;

enum {
	ROS_MQ_TS             = 0x01,
	ROS_ROBOT_POS         = 0x02,
	ROS_GRID_DATA         = 0x03,
	ROS_WP_TARGET         = 0x04,
	ROS_WAY_POINT         = 0x05,
	ROS_CLEAN_REGION      = 0x06,
	ROS_CUR_VEL           = 0x07,
	ROS_VIRTUAL_WALL      = 0x08,
	ROS_DOCK_STARTUP_POSE = 0x09,
	ROS_DOCK_AHEAD_POSE   = 0x0A,
	ROS_LOG               = 0x0B,
	ROS_ROOM_SEGMENT      = 0x0C,
	ROS_LASER_OBSTACLES   = 0x0D,
	ROS_LINE_LASER        = 0x0E,
	ROS_ESLAM_POSE        = 0x0F,
	ROS_HOSLAM_POSE       = 0x10,
	ROS_EULER_ANGLE       = 0x11,
};

typedef void(*rosbag_callback_t)(const int type, char* buf, int len);

std::string type2name(uint8_t type) {
	std::string name;
	switch (type) {
	case ROS_MQ_TS:
		name = "mq_ts";
		break;
	case ROS_ROBOT_POS:
		name = "robot_pos";
		break;
	case ROS_GRID_DATA:
		name = "grid_data";
		break;
	case ROS_WP_TARGET:
		name = "wp_target";
		break;
	case ROS_WAY_POINT:
		name = "way_point";
		break;
	case ROS_CLEAN_REGION:
		name = "clean_region";
		break;
	case ROS_CUR_VEL:
		name = "cur_vel";
		break;
	case ROS_VIRTUAL_WALL:
		name = "virtual_wall";
		break;
	case ROS_DOCK_STARTUP_POSE:
		name = "dock_startup_pose";
		break;
	case ROS_DOCK_AHEAD_POSE:
		name = "dock_ahead_pose";
		break;
	case ROS_LOG:
		name = "log";
		break;
	case ROS_ROOM_SEGMENT:
		name = "room_segment";
		break;
	case ROS_LASER_OBSTACLES:
		name = "laser";
		break;
	case ROS_LINE_LASER:
		name = "line_laser";
		break;
	case ROS_ESLAM_POSE:
		name = "eslam_pose";
		break;
	case ROS_HOSLAM_POSE:
		name = "hoslam_pose";
		break;
	case ROS_EULER_ANGLE:
		name = "euler_angle";
		break;
	default:
		name = "Unknown";
		break;
	}
	return name;
}

void HandlingParameter(int argc, char** argv) {
	if (argc < 2) {
		fprintf(stderr, "Usage: converter <input file> [output path] [log]\n");
		exit(-1);
	}

	input_path = argv[1];
	std::string file_name;
	for (auto it = file_type.begin(); it != file_type.end(); ++it) {
		std::regex pattern(R"([^\\]*$)");
		std::smatch match;
		if (std::regex_search(input_path, match, pattern)) {
			std::string matched = match.str();
			if (matched.find(it->first.c_str()) != std::string::npos) {
				it->second = true;
				file_name = matched;
				bag_name = file_name.substr(0, file_name.find(it->first.c_str()) - 1);
			}
		}
	}
	output_path = input_path.substr(0, input_path.find(file_name.c_str()));
	if (argc >= 3) {
		output_path = argv[2];
		if (output_path.back() != '\\')
			output_path.append("\\");
	}
	seq_writer.open(output_path, bag_name);
	if (argc >= 4)
		if (strcmp(argv[3], "log") == 0) {
			//std::string log_out_path = output_path + bag_name + "\\" + bag_name + ".txt";
			std::string log_out_path = output_path + "\\" + bag_name + ".txt";
			ofs.open(log_out_path, std::ios::out | std::ios::app);
			log_file_write = true;
		}
}

void init() {
	vw_pz_t vw_pz(1000.f, 1000.f, 0.f, TF_WRITE_NUMBER);
	for(int i = 0; i < 9; i++){
		virtual_wall_list.push_back(vw_pz);
		penalty_zone_list.push_back(vw_pz);
	}
	dock_startup_pose.x = 1000.f;
	dock_startup_pose.y = 1000.f;
	dock_startup_pose.theta = 0.f;
	dock_startup_pose.flag = TF_WRITE_NUMBER;
	dock_ahead_pose.x = 1000.f;
	dock_ahead_pose.y = 1000.f;
	dock_ahead_pose.theta = 0.f;
	dock_ahead_pose.flag = TF_WRITE_NUMBER;
}

unsigned int Checksum(const char* data, int size) {
	unsigned int checksum = 0;
	for (int i = 0; i < size; i++) {
		checksum += static_cast<unsigned char>(data[i]);
	}
	return checksum;
}

void calculateErrorRates(const std::map<std::string, int>& totalCounts, const std::map<std::string, int>& errorCounts, std::map<std::string, double>& errorRates) {
	for (const auto& pair : totalCounts) {
		const std::string& key = pair.first;
		int totalCount = pair.second;

		// 检查错误数的 std::map 中是否存在相同的键
		if (errorCounts.count(key) > 0) {
			int errorCount = errorCounts.at(key);
			double errorRate = (static_cast<double>(errorCount) / totalCount) * 100.0;
			errorRates[key] = errorRate;
		}
		else {
			errorRates[key] = 0.0; // 如果错误数的 std::map 中不存在相同的键，则错误率为 0
		}
	}
}

void outputErrorMsg() {
	std::cout << std::endl;
	std::cout << "---------------------------------------------------" << std::endl;
	std::cout << std::setw(20) << std::left << "Channel";
	std::cout << std::setw(15) << std::left << "Error Rate";
	std::cout << std::setw(15) << std::left << "Error/Total" << std::endl;
	std::cout << "---------------------------------------------------" << std::endl;
	calculateErrorRates(channerl_num, channerl_err, channerl_error_rates);
	for (const auto& item : channerl_error_rates) {
		std::cout << std::setw(20) << std::left << item.first;
		std::cout << std::setw(7) << std::right << std::fixed << std::setprecision(2) << item.second << "%";
		std::cout << std::setw(11) << std::right << std::fixed << channerl_err[item.first] << " / " << channerl_num[item.first] << std::endl;
	}
	std::cout << "---------------------------------------------------" << std::endl;
	std::cout << std::setw(20) << std::left << "Total";
	std::cout << std::setw(7) << std::right << (static_cast<double>(errnum) / total) * 100.0 << "%";
	std::cout << std::setw(11) << std::right << std::fixed << errnum << "/" << total << std::endl;
	std::cout << "---------------------------------------------------" << std::endl;
}

float get_distance(const float x1, const float y1, const float x2, const float y2)
{
	float dx = x1 - x2;
	float dy = y1 - y2;
	return sqrtf(dx * dx + dy * dy);
}

void processing_vw_pz_data(virtual_wall_t* vw_pz) {
	switch (vw_pz->cmd) {
	case VIRTUAL_WALL_CLEAR: {
		virtual_wall_number = 0;
		penalty_zone_number = 0;
		for (int i = 0; i < VW_PZ_MAX_NUMBER; i++) {
			virtual_wall_list[i].x = 1000;
			virtual_wall_list[i].y = 1000;
			virtual_wall_list[i].angle = 0;
			virtual_wall_list[i].flag = TF_WRITE_NUMBER;
			penalty_zone_list[i].x = 1000;
			penalty_zone_list[i].y = 1000;
			penalty_zone_list[i].angle = 0;
			penalty_zone_list[i].flag = TF_WRITE_NUMBER;
		}
		break;
	}
	case VIRTUAL_WALL_ADD_LINE: {
		virtual_wall_number++;
		float x1 = vw_pz->points[1];
		float y1 = -vw_pz->points[0];
		float x2 = vw_pz->points[3];
		float y2 = -vw_pz->points[2];
		std::string vw_template = "<?xml version=\"1.0\"?><robot name=\"vw{n}\"><material name=\"yellow\"><color rgba=\"1 1 0 0.5\"/></material><material name=\"red\"><color rgba=\"1 0 0 0.4\"/></material><link name=\"vw{n}\"><visual><geometry><box size=\"{vw_l} 0.01 0.01\"/></geometry><material name=\"yellow\"/></visual></link><link name=\"vw_ext{n}\"><visual><geometry><box size=\"{vw_ext_l} {vw_ext_w} 0.01\"/></geometry><origin rpy=\"0 0 0\" xyz=\"0 0 -0.01\"/><material name=\"red\"/></visual></link><joint name=\"vw_ext{n}\" type=\"fixed\"><parent link=\"vw{n}\"/><child link=\"vw_ext{n}\"/></joint></robot>";
		std::string result = vw_template;
		std::string n = std::to_string(virtual_wall_number);
		size_t pos = result.find("{n}");
		while (pos != std::string::npos) {
			result.replace(pos, 3, n);
			pos = result.find("{n}", pos + n.length());
		}
		float vw_l = get_distance(x1, y1, x2, y2);
		float vw_ext_w = 2 * vw_pz->ext + 0.01;
		float vw_ext_l = vw_l + 2 * vw_pz->ext;
		pos = result.find("{vw_l}");
		if (pos != std::string::npos) {
			result.replace(pos, 6, std::to_string(vw_l));
		}
		pos = result.find("{vw_ext_l}");
		if (pos != std::string::npos) {
			result.replace(pos, 10, std::to_string(vw_ext_l));
		}
		pos = result.find("{vw_ext_w}");
		if (pos != std::string::npos) {
			result.replace(pos, 10, std::to_string(vw_ext_w));
		}
		std_msgs::msg::String vw_model;
		vw_model.data = result;
		std::string vw_topicname = "vw" + n;
		seq_writer.write(vw_model, RCUTILS_MS_TO_NS(last_ms), vw_topicname);
		virtual_wall_list[virtual_wall_number - 1].x = (x1 + x2) / 2;
		virtual_wall_list[virtual_wall_number - 1].y = (y1 + y2) / 2;
		virtual_wall_list[virtual_wall_number - 1].angle = atan2f(y2 - y1, x2 - x1);
		virtual_wall_list[virtual_wall_number - 1].flag = TF_WRITE_NUMBER;
		break;
	}
	case VIRTUAL_WALL_ADD_QUAD: {
		penalty_zone_number++;
		float x1 = vw_pz->points[1];
		float y1 = -vw_pz->points[0];
		float x2 = vw_pz->points[3];
		float y2 = -vw_pz->points[2];
		float x3 = vw_pz->points[5];
		float y3 = -vw_pz->points[4];
		float x4 = vw_pz->points[7];
		float y4 = -vw_pz->points[6];
		std::string pzone_template = "<?xml version=\"1.0\"?><robot name=\"pz{n}\"><material name=\"yellow\"><color rgba=\"1 1 0 0.5\"/></material><material name=\"red\"><color rgba=\"1 0 0 0.4\"/></material><link name=\"pz{n}\"><visual><geometry><box size=\"{pz_l} 0.01 0.01\"/></geometry><origin rpy=\"0 0 0\" xyz=\"0 {pz_w/2} 0\"/><material name=\"yellow\"/></visual><visual><geometry><box size=\"{pz_l} 0.01 0.01\"/></geometry><origin rpy=\"0 0 0\" xyz=\"0 -{pz_w/2} 0\"/><material name=\"yellow\"/></visual><visual><geometry><box size=\"{pz_w} 0.01 0.01\"/></geometry><origin rpy=\"0 0 1.57\" xyz=\"{pz_l/2} 0 0\"/><material name=\"yellow\"/></visual><visual><geometry><box size=\"{pz_w} 0.01 0.01\"/></geometry><origin rpy=\"0 0 1.57\" xyz=\"-{pz_l/2} 0 0\"/><material name=\"yellow\"/></visual></link><link name=\"pz_ext{n}\"><visual><geometry><box size=\"{pz_ext_l} {pz_ext_w} 0.01\"/></geometry><origin rpy=\"0 0 0\" xyz=\"0 0 -0.01\"/><material name=\"red\"/></visual></link><joint name=\"pz{n}\" type=\"fixed\"><parent link=\"pz_ext{n}\"/><child link=\"pz{n}\"/></joint></robot>";
		std::string result = pzone_template;
		std::string num = std::to_string(penalty_zone_number);
		size_t pos = result.find("{n}");
		while (pos != std::string::npos) {
			result.replace(pos, 3, num);
			pos = result.find("{n}", pos + num.length());
		}
		float pz_l = get_distance(x1, y1, x2, y2);
		float pz_w = get_distance(x2, y2, x3, y3);
		float pz_ext_l = pz_l + 2 * vw_pz->ext;
		float pz_ext_w = pz_w + 2 * vw_pz->ext;
		pos = result.find("{pz_l}");
		while (pos != std::string::npos) {
			result.replace(pos, 6, std::to_string(pz_l));
			pos = result.find("{pz_l}", pos + std::to_string(pz_l).length());
		}
		pos = result.find("{pz_w}");
		while (pos != std::string::npos) {
			result.replace(pos, 6, std::to_string(pz_w));
			pos = result.find("{pz_w}", pos + std::to_string(pz_w).length());
		}
		pos = result.find("{pz_l/2}");
		while (pos != std::string::npos) {
			result.replace(pos, 8, std::to_string(pz_l / 2));
			pos = result.find("{pz_l/2}", pos + std::to_string(pz_l).length());
		}
		pos = result.find("{pz_w/2}");
		while (pos != std::string::npos) {
			result.replace(pos, 8, std::to_string(pz_w / 2));
			pos = result.find("{pz_w/2}", pos + std::to_string(pz_w).length());
		}
		pos = result.find("{pz_ext_l}");
		if (pos != std::string::npos) {
			result.replace(pos, 10, std::to_string(pz_ext_l));
		}
		pos = result.find("{pz_ext_w}");
		if (pos != std::string::npos) {
			result.replace(pos, 10, std::to_string(pz_ext_w));
		}
		std_msgs::msg::String pz_model;
		pz_model.data = result;

		std::string vw_topicname = "pz" + num;
		seq_writer.write(pz_model, RCUTILS_MS_TO_NS(last_ms), vw_topicname);
		penalty_zone_list[penalty_zone_number - 1].x = (x1 + x3) / 2;
		penalty_zone_list[penalty_zone_number - 1].y = (y1 + y3) / 2;
		penalty_zone_list[penalty_zone_number - 1].angle = atan2f(y2 - y1, x2 - x1);
		penalty_zone_list[penalty_zone_number - 1].flag = TF_WRITE_NUMBER;
		break;
	}
	case VIRTUAL_WALL_CLEAR_LINES: {
		virtual_wall_number = 0;
		for (int i = 0; i < VW_PZ_MAX_NUMBER; i++) {
			virtual_wall_list[i].x = 1000;
			virtual_wall_list[i].y = 1000;
			virtual_wall_list[i].angle = 0;
			virtual_wall_list[i].flag = TF_WRITE_NUMBER;
		}
		break;
	}
	case VIRTUAL_WALL_CLEAR_QUADS: {
		penalty_zone_number = 0;
		for (int i = 0; i < VW_PZ_MAX_NUMBER; i++) {
			penalty_zone_list[i].x = 1000;
			penalty_zone_list[i].y = 1000;
			penalty_zone_list[i].angle = 0;
			penalty_zone_list[i].flag = TF_WRITE_NUMBER;
		}
		break;
	}
	case VIRTUAL_WALL_ADD_MOP_QUAD:
		//TODO
		break;
	case VIRTUAL_WALL_ADD_SWEEP_QUAD:
		//TODO
		break;
	}
}

void adebug_callback(const char* channel, char* buffer, int len) {
	//printf("channel=%s\n", channel);
	if (strcmp(channel, "grid_param") == 0) {
		grid_param_t* grid_param = (grid_param_t*)buffer;
		//printf("cell_size=%lf\n", grid_param->cell_size);
	}
	else if (strcmp(channel, "grid_data") == 0) {
		grid_data_debug_t* grid_data = (grid_data_debug_t*)buffer;
		grid_map_d.orig_cell[0] = grid_data->orig_cell[0];
		grid_map_d.orig_cell[1] = grid_data->orig_cell[1];
		grid_map_d.width = grid_data->width;
		grid_map_d.height = grid_data->height;
		//printf("grid, id=%d, ms=%d\n", grid_data->grid_id, last_ms);

		nav_msgs::msg::OccupancyGrid myMap;
		myMap.info.map_load_time;
		myMap.info.resolution = 1.0f / grid_data->cells_per_unit;//[m/cell]
		myMap.info.width = grid_data->width;
		myMap.info.height = grid_data->height;
		myMap.info.origin.position.x = -grid_data->orig_cell[0] * 0.05; //m
		myMap.info.origin.position.y = -grid_data->orig_cell[1] * 0.05; //m
		myMap.info.origin.position.z = 0.0;
		myMap.info.origin.orientation.x = 0.0;
		myMap.info.origin.orientation.y = 0.0;
		myMap.info.origin.orientation.z = 0.0;
		myMap.info.origin.orientation.w = 1.0;

		uint8_t* data = (uint8_t*)&grid_data->cells[0];
		//clean_region
		int x1 = grid_data->orig_cell[0] + clean_region.lt[1] / 0.05;
		int y1 = grid_data->orig_cell[1] - clean_region.lt[0] / 0.05;
		int x2 = grid_data->orig_cell[0] + clean_region.rb[1] / 0.05;
		int y2 = grid_data->orig_cell[1] - clean_region.rb[0] / 0.05;
		if (x1 < x2) {
			int tmp = x2;
			x2 = x1;
			x1 = tmp;
		}
		if (y1 < y2) {
			int tmp = y2;
			y2 = y1;
			y1 = tmp;
		}
		if (x1 >= 0 && y1 >= 0 && x2 >= 0 && y2 >= 0 && y1 <= grid_data->height && y2 <= grid_data->height && x1 <= grid_data->width && x2 <= grid_data->width) {
			for (int x = x1; x > x2; x--) {
				data[y1 * grid_data->width + x] = 0;
				data[y2 * grid_data->width + x] = 0;
			}
			for (int y = y1; y > y2; y--) {
				data[y * grid_data->width + x1] = 0;
				data[y * grid_data->width + x2] = 0;
			}
		}

		//coloring
		for (int y = 0; y < grid_data->height; ++y) {
			for (int x = 0; x < grid_data->width; ++x) {
				if (y * grid_data->width + x >= grid_data->cells.size()) return;
				uint8_t src = data[y * grid_data->width + x];
				int8_t v = -1;
				if (src == 0) {  //clean_region
					v = 127;
					myMap.data.push_back(v);
					continue;
				}
				if (src == 1) {  //virtual wall
					v = -3;
					myMap.data.push_back(v);
					continue;
				}
				if (src == 2) {  //virtual wall extend
					v = -128;
					myMap.data.push_back(v);
					continue;
				}
				if (src & (1 << 1)) { //obstacle
					v = 85;
				}
				else if (src & (1 << 3)) { //cliff
					v = 70;
				}
				else if (src & (1 << 5)) { //edge_cleaned
					v = -80;
				}
				else if (src & (1 << 4)) { //path
					v = 40;
				}
				else if (src & (1 << 0)) { //free
					v = 0;
					if (~src & (1 << 7)) {
						v = 25;
					}
				}
				else if (src & (1 << 6)) { //cleaned_path
					v = -1;
				}
				else if (src & (1 << 7)) { //seal
					v = -1;
				}
				else {
					v = -128;
				}
				myMap.data.push_back(v);
			}
		}
		myMap.header.frame_id = "abao";
		myMap.header.stamp = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		seq_writer.write(myMap, RCUTILS_MS_TO_NS(last_ms), "map");
	}
	else if (strcmp(channel, "mq_ts") == 0) {
		if (first_ms == 0) {
			first_ms = *(uint32_t*)buffer;
		}
		last_ms = *(uint32_t*)buffer;
		//std::cout << RCUTILS_MS_TO_NS(last_ms) << std::endl;
	}
	else if (strcmp(channel, "robot_pos") == 0) {
		robot_pos_t* tmp = (robot_pos_t*)buffer;
		fusion_pose.x = tmp->x;
		fusion_pose.y = tmp->y;
		fusion_pose.theta = tmp->theta;
		//fusion_pose
		tf2_msgs::msg::TFMessage tfmsg;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::TransformStamped tf;
		tf.header.frame_id = "abao";
		tf.header.stamp = t;
		tf.child_frame_id = "fusion";
		tf.transform.translation.x = tmp->y;
		tf.transform.translation.y = -tmp->x;
		tf.transform.translation.z = 0;
		tf2::Quaternion q;
		q.setRPY(0.0, 0.0, tmp->theta - 1.57);
		tf.transform.rotation.x = q.getX();
		tf.transform.rotation.y = q.getY();
		tf.transform.rotation.z = q.getZ();
		tf.transform.rotation.w = q.getW();
		tfmsg.transforms.push_back(tf);
		tf.child_frame_id = "fusion_or";
		tfmsg.transforms.push_back(tf);

		//dock_startup
		if (dock_startup_pose.flag-- > 0) {
			tf.transform.translation.x = dock_startup_pose.y;
			tf.transform.translation.y = -dock_startup_pose.x;
			tf.transform.translation.z = 0;
			tf.child_frame_id = "dock_startup";
			q.setRPY(0.0, 0.0, dock_startup_pose.theta - 1.57);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
			tf.child_frame_id = "dock_startup_or";
			tfmsg.transforms.push_back(tf);
		}

		//dock_ahead
		if (dock_ahead_pose.flag-- > 0) {
			tf.transform.translation.x = dock_ahead_pose.y;
			tf.transform.translation.y = -dock_ahead_pose.x;
			tf.transform.translation.z = 0;
			tf.child_frame_id = "dock_ahead";
			q.setRPY(0.0, 0.0, dock_ahead_pose.theta - 1.57);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
			tf.child_frame_id = "dock_ahead_or";
			tfmsg.transforms.push_back(tf);
		}

		//map
		if (map_or_num-- > 0) {
			tf.transform.translation.x = 0;
			tf.transform.translation.y = 0;
			tf.transform.translation.z = 0;
			tf.child_frame_id = "map_or";
			q.setRPY(0.0, 0.0, -1.57);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
		}

		//virtual wall
		for (int i = 0; i < VW_PZ_MAX_NUMBER; i++) {
			if (virtual_wall_list[i].flag-- <= 0) continue;
			tf.transform.translation.x = virtual_wall_list[i].x;
			tf.transform.translation.y = virtual_wall_list[i].y;
			tf.transform.translation.z = 0.05;
			tf.child_frame_id = "vw" + std::to_string(i + 1);
			q.setRPY(0.0, 0.0, virtual_wall_list[i].angle);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
			tf.child_frame_id = "vw_ext" + std::to_string(i + 1);
			tfmsg.transforms.push_back(tf);
		}

		//penalty zone
		for (int i = 0; i < VW_PZ_MAX_NUMBER; i++) {
			if (penalty_zone_list[i].flag-- <= 0) continue;
			tf.transform.translation.x = penalty_zone_list[i].x;
			tf.transform.translation.y = penalty_zone_list[i].y;
			tf.transform.translation.z = 0.05;
			tf.child_frame_id = "pz" + std::to_string(i + 1);
			q.setRPY(0.0, 0.0, penalty_zone_list[i].angle);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
			tf.child_frame_id = "pz_ext" + std::to_string(i + 1);
			tfmsg.transforms.push_back(tf);
		}
		seq_writer.write(tfmsg, RCUTILS_MS_TO_NS(last_ms), "tf");
	}
	else if (strcmp(channel, "ir_dock_real_pose") == 0) {
		robot_pos_t* tmp = (robot_pos_t*)buffer;
		eslam_pose.x = tmp->x;
		eslam_pose.y = tmp->y;
		eslam_pose.theta = tmp->theta;

		tf2_msgs::msg::TFMessage tfmsg;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::TransformStamped tf;
		tf.header.frame_id = "abao";
		tf.header.stamp = t;
		tf.child_frame_id = "eslam";
		tf.transform.translation.x = tmp->y;
		tf.transform.translation.y = -tmp->x;
		tf.transform.translation.z = 0;
		tf2::Quaternion q;
		q.setRPY(0.0, 0.0, tmp->theta - 1.57);
		tf.transform.rotation.x = q.getX();
		tf.transform.rotation.y = q.getY();
		tf.transform.rotation.z = q.getZ();
		tf.transform.rotation.w = q.getW();
		tfmsg.transforms.push_back(tf);
		tf.child_frame_id = "eslam_or";
		tfmsg.transforms.push_back(tf);
		seq_writer.write(tfmsg, RCUTILS_MS_TO_NS(last_ms), "tf");
	}
	else if (strcmp(channel, "eslam_position") == 0) {
		robot_pos_t* tmp = (robot_pos_t*)buffer;
		eslam_pose.x = tmp->x;
		eslam_pose.y = tmp->y;
		eslam_pose.theta = tmp->theta;
		tf2_msgs::msg::TFMessage tfmsg;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::TransformStamped tf;
		tf.header.frame_id = "abao";
		tf.header.stamp = t;
		tf.child_frame_id = "hoslam";
		tf.transform.translation.x = tmp->y;
		tf.transform.translation.y = -tmp->x;
		tf.transform.translation.z = 0;
		tf2::Quaternion q;
		q.setRPY(0.0, 0.0, tmp->theta - 1.57);
		tf.transform.rotation.x = q.getX();
		tf.transform.rotation.y = q.getY();
		tf.transform.rotation.z = q.getZ();
		tf.transform.rotation.w = q.getW();
		tfmsg.transforms.push_back(tf);
		tf.child_frame_id = "hoslam_or";
		tfmsg.transforms.push_back(tf);
		seq_writer.write(tfmsg, RCUTILS_MS_TO_NS(last_ms), "tf");
	}
	else if (strcmp(channel, "log") == 0) {
		char* ptr = NULL;
		char* p = strtok_s(buffer, "\r\n", &ptr);
		while (p != NULL)
		{
			//std::cout << "len: " << len << ", log: " << p << std::endl;
			logData.data = p;
			if (log_file_write) {
				ofs << p << std::endl;
			}
			//errorHandler->filter(p, last_ms);

			seq_writer.write(logData, RCUTILS_MS_TO_NS(last_ms), "log");
			p = strtok_s(NULL, "\r\n", &ptr);
		}
	}
	else if (strcmp(channel, "clean_region") == 0) {
		clean_region_t* tmp = (clean_region_t*)buffer;
		//printf("%f, %f, %f, %f, id:%f\n", tmp->lt[0], tmp->lt[1], tmp->rb[0], tmp->rb[1], tmp->region_id);
		clean_region.lt[0] = tmp->lt[0];
		clean_region.lt[1] = tmp->lt[1];
		clean_region.rb[0] = tmp->rb[0];
		clean_region.rb[1] = tmp->rb[1];
	}
	else if (strcmp(channel, "dock_startup_pose") == 0) {
		robot_pos_t* tmp = (robot_pos_t*)buffer;
		dock_startup_pose.x = tmp->x;
		dock_startup_pose.y = tmp->y;
		dock_startup_pose.theta = tmp->theta;
		dock_startup_pose.flag = TF_WRITE_NUMBER;
		//printf("%f, %f, %f\n", tmp->x, tmp->y, tmp->z);
	}
	else if (strcmp(channel, "dock_ahead_pose") == 0) {
		robot_pos_t* tmp = (robot_pos_t*)buffer;
		dock_ahead_pose.x = tmp->x;
		dock_ahead_pose.y = tmp->y;
		dock_ahead_pose.theta = tmp->theta;
		dock_ahead_pose.flag = TF_WRITE_NUMBER;
		//printf("%f, %f, %f\n", tmp->x, tmp->y, tmp->z);
	}
	else if (strcmp(channel, "virtual_wall") == 0) {
		virtual_wall_t* tmp = (virtual_wall_t*)buffer;
		processing_vw_pz_data(tmp);
	}
	else if (strcmp(channel, "wp_target") == 0) {
		way_point_path.poses.clear();
		wp_target_t* tmp = (wp_target_t*)buffer;
		//printf("wp target: %f, %f\n", tmp->x, tmp->y);
		geometry_msgs::msg::PointStamped point;
		point.point.x = tmp->y;
		point.point.y = -tmp->x;
		point.point.z = 0;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		point.header.stamp = t;
		point.header.frame_id = "abao";
		seq_writer.write(point, RCUTILS_MS_TO_NS(last_ms), "wp_target");
	}
	else if (strcmp(channel, "waypoint") == 0) {
		way_point_t* tmp = (way_point_t*)buffer;
		//printf("way point: %f, %f\n", tmp->x, tmp->y);
		geometry_msgs::msg::PoseStamped poseStamped;
		poseStamped.pose.position.x = tmp->y;
		poseStamped.pose.position.y = -tmp->x;
		poseStamped.pose.position.z = 0;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		poseStamped.header.stamp = t;
		poseStamped.header.frame_id = "abao";
		way_point_path.poses.push_back(poseStamped);
		way_point_path.header.frame_id = "abao";
		way_point_path.header.stamp = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		seq_writer.write(way_point_path, RCUTILS_MS_TO_NS(last_ms), "way_point");
	}
	else if (strcmp(channel, "room_vw") == 0) {
		region_lines_t* tmp = (region_lines_t*)buffer;
		region_line_t* lines = tmp->lines;

		nav_msgs::msg::Path room_segment_path;
		geometry_msgs::msg::PoseStamped poseStamped;
		poseStamped.pose.position.z = 0;
		float first_point_x = lines->x0;
		float first_point_y = lines->y0;
		poseStamped.pose.position.x = first_point_y;
		poseStamped.pose.position.y = -first_point_x;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		poseStamped.header.stamp = t;
		poseStamped.header.frame_id = "abao";
		room_segment_path.poses.push_back(poseStamped);
		for (int i = 0; i < tmp->n; i++) {
			poseStamped.pose.position.x = lines->y1;
			poseStamped.pose.position.y = -lines->x1;

			rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
			poseStamped.header.stamp = t;
			poseStamped.header.frame_id = "abao";
			room_segment_path.poses.push_back(poseStamped);
			lines++;
		}
		poseStamped.pose.position.x = first_point_y;
		poseStamped.pose.position.y = -first_point_x;
		t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		poseStamped.header.stamp = t;
		poseStamped.header.frame_id = "abao";
		room_segment_path.poses.push_back(poseStamped);

		room_segment_path.header.frame_id = "abao";
		room_segment_path.header.stamp = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));

		seq_writer.write(room_segment_path, RCUTILS_MS_TO_NS(last_ms), "room_vw");
	}
	else if (strcmp(channel, "room_segment") == 0) {
		adbg_spec_t* tmp = (adbg_spec_t*)buffer;
		room_polygon_t room_polygon = tmp->polygon;
		pose_t* points = room_polygon.points;

		//Path
		if (tmp->id >= 0) {
			nav_msgs::msg::Path room_segment;

			geometry_msgs::msg::PoseStamped point;
			point.pose.position.z = 0;
			if (room_polygon.n <= 32) {
				float first_point_x = points->x;
				float first_point_y = points->y;
				for (int i = 0; i < room_polygon.n; i++) {
					//printf("%f, %f\t", points->y, -points->x);

					point.pose.position.x = points->y;
					point.pose.position.y = -points->x;

					room_segment.poses.push_back(point);
					points++;
				}
				//printf("\n");
				point.pose.position.x = first_point_y;
				point.pose.position.y = -first_point_x;
				room_segment.poses.push_back(point);
			}

			rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
			room_segment.header.stamp = t;
			room_segment.header.frame_id = "abao";

			seq_writer.write(room_segment, RCUTILS_MS_TO_NS(last_ms), "room_segment" + std::to_string(tmp->id));
		}
	}
	else if (strcmp(channel, "cur_vel") == 0) {
		cur_vel_t* tmp = (cur_vel_t*)buffer;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::PointStamped vel;
		vel.point.x = tmp->vel[0];
		vel.point.y = tmp->vel[1];
		vel.point.z = 0;
		vel.header.stamp = t;
		vel.header.frame_id = "abao";
		seq_writer.write(vel, RCUTILS_MS_TO_NS(last_ms), "cur_vel_");
	}
	else if (strcmp(channel, "euler_angle") == 0) {
		float* tmp = (float*)buffer;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::PointStamped vel;
		vel.point.x = tmp[0];
		vel.point.y = tmp[1];
		vel.point.z = tmp[2];
		vel.header.stamp = t;
		vel.header.frame_id = "abao";
		seq_writer.write(vel, RCUTILS_MS_TO_NS(last_ms), "euler_angle");
	}
	else if (strcmp(channel, "line_laser_obs") == 0) {
		float threshold = 0.0001;
		int point_num = 0;
		std::vector<AM_xyz> line_laser_obs;
		char buf[184];
		memcpy(buf, buffer, 184);
		line_laser_obs_t* tmp = (line_laser_obs_t*)buf;
		for (size_t i = 0; i < 15; i++) {
			if ((fabs(tmp->points[i].x) < threshold) && (fabs(tmp->points[i].y) < threshold)) continue;
			AM_xyz t;
			t.x = tmp->points[i].x;
			t.y = tmp->points[i].y;
			t.z = tmp->points[i].z;
			line_laser_obs.push_back(t);
			point_num++;
		}
		sensor_msgs::msg::PointCloud2 point_cloud;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		point_cloud.header.stamp = t;
		point_cloud.header.frame_id = "abao";
		point_cloud.height = 1;
		point_cloud.width = point_num;
		point_cloud.is_bigendian = false;
		point_cloud.is_dense = true;
		point_cloud.fields.resize(3);
		point_cloud.fields[0].name = "x";
		point_cloud.fields[0].offset = 0;
		point_cloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[0].count = 1;
		point_cloud.fields[1].name = "y";
		point_cloud.fields[1].offset = 4;
		point_cloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[1].count = 1;
		point_cloud.fields[2].name = "z";
		point_cloud.fields[2].offset = 8;
		point_cloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[2].count = 1;
		point_cloud.point_step = 12;
		point_cloud.row_step = point_cloud.point_step * point_cloud.width;
		point_cloud.data.resize(point_cloud.row_step);
		uint8_t* data = point_cloud.data.data();
		int offset = 0;
		for (auto obs : line_laser_obs) {
			float x, y;
			x = obs.y;
			y = -obs.x;
			float z = 0.01;
			std::memcpy(&data[offset], &x, sizeof(float)); offset += sizeof(float);
			std::memcpy(&data[offset], &y, sizeof(float)); offset += sizeof(float);
			std::memcpy(&data[offset], &z, sizeof(float)); offset += sizeof(float);
		}
		seq_writer.write(point_cloud, RCUTILS_MS_TO_NS(last_ms), "line_obs");
		
		visualization_msgs::msg::Marker line_laser_height;
		line_laser_height.ns = "height";
		line_laser_height.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
		line_laser_height.action = visualization_msgs::msg::Marker::ADD;
		line_laser_height.scale.x = 0.02;
		line_laser_height.scale.y = 0.02;
		line_laser_height.scale.z = 0.02;
		line_laser_height.color.r = 0.0;
		line_laser_height.color.g = 0.0;
		line_laser_height.color.b = 0.0;
		line_laser_height.color.a = 1.0;
		line_laser_height.pose.orientation.x = 0.0;
		line_laser_height.pose.orientation.y = 0.0;
		line_laser_height.pose.orientation.z = 0.0;
		line_laser_height.pose.orientation.w = 1.0;
		builtin_interfaces::msg::Duration lifetime;
		lifetime.sec = 0;
		lifetime.nanosec = 0;
		line_laser_height.lifetime = lifetime;
		line_laser_height.header.stamp = t;
		line_laser_height.header.frame_id = "abao";
		for (auto obs : line_laser_obs) {
			line_laser_height.id = line_laser_id++;
			line_laser_height.pose.position.x = obs.y - 0.004;
			line_laser_height.pose.position.y = -obs.x;
			line_laser_height.pose.position.z = 0.015;
			//line_laser_height.pose.position.x = obs.y - 0.004;
			//line_laser_height.pose.position.y = -obs.x - 0.02;
			//line_laser_height.pose.position.z = 0.01;
			int height = static_cast<int>(obs.z * 1000);
			line_laser_height.text = std::to_string(height);
			seq_writer.write(line_laser_height, RCUTILS_MS_TO_NS(last_ms), "line_h");
		}
	}
	else if (strcmp(channel, "laser_obstacles") == 0) {
		sensor_msgs::msg::PointCloud2 point_cloud;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		point_cloud.header.stamp = t;
		point_cloud.header.frame_id = "abao";
		point_cloud.height = 1;
		point_cloud.width = len / 8;
		point_cloud.is_bigendian = false;
		point_cloud.is_dense = true;
		point_cloud.fields.resize(3);
		point_cloud.fields[0].name = "x";
		point_cloud.fields[0].offset = 0;
		point_cloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[0].count = 1;
		point_cloud.fields[1].name = "y";
		point_cloud.fields[1].offset = 4;
		point_cloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[1].count = 1;
		point_cloud.fields[2].name = "z";
		point_cloud.fields[2].offset = 8;
		point_cloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[2].count = 1;
		point_cloud.point_step = 12;
		point_cloud.row_step = point_cloud.point_step * point_cloud.width;
		point_cloud.data.resize(point_cloud.row_step);
		uint8_t* data = point_cloud.data.data();
		int offset = 0;
		for (size_t i = 0; i < len; i = i + 8) {
			char buf[8];
			memcpy(buf, buffer + i, 8);
			laser_obstacles_t* tmp = (laser_obstacles_t*)buf;

			float x, y;
			x = (-tmp->x) * cos(fusion_pose.theta) - (-tmp->y) * sin(fusion_pose.theta);
			y = (-tmp->x) * sin(fusion_pose.theta) + (-tmp->y) * cos(fusion_pose.theta);
			x = x + fusion_pose.y;
			y = y - fusion_pose.x;
			float z = 0.01;

			std::memcpy(&data[offset], &x, sizeof(float)); offset += sizeof(float);
			std::memcpy(&data[offset], &y, sizeof(float)); offset += sizeof(float);
			std::memcpy(&data[offset], &z, sizeof(float)); offset += sizeof(float);
		}
		seq_writer.write(point_cloud, RCUTILS_MS_TO_NS(last_ms), "laser_obs");
	}
}

void rosbag_callback(const int type, char* buf, int len) {
	//printf("channel=%s\n", type2name(type));
	if (type != ROS_MQ_TS && last_ms == 0 || buf == nullptr) {
		return;
	}
	if (type == ROS_MQ_TS) {
		if (first_ms == 0) {
			first_ms = *(uint32_t*)buf;
		}
		last_ms = *(uint32_t*)buf;
	}
	else if (type == ROS_CUR_VEL) {
		cur_vel_t* tmp = (cur_vel_t*)buf;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::PointStamped vel;
		vel.point.x = tmp->vel[0];
		vel.point.y = -tmp->vel[1];
		vel.point.z = 0;
		vel.header.stamp = t;
		vel.header.frame_id = "abao";
		seq_writer.write(vel, RCUTILS_MS_TO_NS(last_ms), "cur_vel_");
	}
	else if (type == ROS_ROBOT_POS) {
		robot_pos_t* tmp = (robot_pos_t*)buf;
		fusion_pose.x = tmp->x;
		fusion_pose.y = tmp->y;
		fusion_pose.theta = tmp->theta;
		//fusion_pose
		tf2_msgs::msg::TFMessage tfmsg;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::TransformStamped tf;
		tf.header.frame_id = "abao";
		tf.header.stamp = t;
		tf.child_frame_id = "fusion";
		tf.transform.translation.x = tmp->y;
		tf.transform.translation.y = -tmp->x;
		tf.transform.translation.z = 0;
		tf2::Quaternion q;
		q.setRPY(0.0, 0.0, tmp->theta - 1.57);
		tf.transform.rotation.x = q.getX();
		tf.transform.rotation.y = q.getY();
		tf.transform.rotation.z = q.getZ();
		tf.transform.rotation.w = q.getW();
		tfmsg.transforms.push_back(tf);
		tf.child_frame_id = "fusion_or";
		tfmsg.transforms.push_back(tf);

		//dock_startup
		if (dock_startup_pose.flag-- > 0) {
			tf.transform.translation.x = dock_startup_pose.y;
			tf.transform.translation.y = -dock_startup_pose.x;
			tf.transform.translation.z = 0;
			tf.child_frame_id = "dock_startup";
			q.setRPY(0.0, 0.0, dock_startup_pose.theta - 1.57);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
			tf.child_frame_id = "dock_startup_or";
			tfmsg.transforms.push_back(tf);
		}

		//dock_ahead
		if (dock_ahead_pose.flag-- > 0) {
			tf.transform.translation.x = dock_ahead_pose.y;
			tf.transform.translation.y = -dock_ahead_pose.x;
			tf.transform.translation.z = 0;
			tf.child_frame_id = "dock_ahead";
			q.setRPY(0.0, 0.0, dock_ahead_pose.theta - 1.57);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
			tf.child_frame_id = "dock_ahead_or";
			tfmsg.transforms.push_back(tf);
		}

		//map
		if (map_or_num-- > 0) {
			tf.transform.translation.x = 0;
			tf.transform.translation.y = 0;
			tf.transform.translation.z = 0;
			tf.child_frame_id = "map_or";
			q.setRPY(0.0, 0.0, -1.57);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
		}

		//virtual wall
		for (int i = 0; i < VW_PZ_MAX_NUMBER; i++) {
			if (virtual_wall_list[i].flag-- <= 0) continue;
			tf.transform.translation.x = virtual_wall_list[i].x;
			tf.transform.translation.y = virtual_wall_list[i].y;
			tf.transform.translation.z = 0.05;
			tf.child_frame_id = "vw" + std::to_string(i + 1);
			q.setRPY(0.0, 0.0, virtual_wall_list[i].angle);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
			tf.child_frame_id = "vw_ext" + std::to_string(i + 1);
			tfmsg.transforms.push_back(tf);
		}

		//penalty zone
		for (int i = 0; i < VW_PZ_MAX_NUMBER; i++) {
			if (penalty_zone_list[i].flag-- <= 0) continue;
			tf.transform.translation.x = penalty_zone_list[i].x;
			tf.transform.translation.y = penalty_zone_list[i].y;
			tf.transform.translation.z = 0.05;
			tf.child_frame_id = "pz" + std::to_string(i + 1);
			q.setRPY(0.0, 0.0, penalty_zone_list[i].angle);
			tf.transform.rotation.x = q.getX();
			tf.transform.rotation.y = q.getY();
			tf.transform.rotation.z = q.getZ();
			tf.transform.rotation.w = q.getW();
			tfmsg.transforms.push_back(tf);
			tf.child_frame_id = "pz_ext" + std::to_string(i + 1);
			tfmsg.transforms.push_back(tf);
		}
		seq_writer.write(tfmsg, RCUTILS_MS_TO_NS(last_ms), "tf");
	}
	else if (type == ROS_WP_TARGET) {
		wp_target_t* tmp = (wp_target_t*)buf;
		geometry_msgs::msg::PointStamped point;
		point.point.x = tmp->y;
		point.point.y = -tmp->x;
		point.point.z = 0;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		point.header.stamp = t;
		point.header.frame_id = "abao";
		seq_writer.write(point, RCUTILS_MS_TO_NS(last_ms), "wp_target");
	}
	else if (type == ROS_WAY_POINT) {
		nav_msgs::msg::Path way_point_msg;
		int num_waypoints;
		std::memcpy(&num_waypoints, buf, sizeof(int));
		way_point_t* way_points = reinterpret_cast<way_point_t*>(buf + sizeof(int));
		for (int i = 0; i < num_waypoints; ++i) {
			float x = way_points[i].x;
			float y = way_points[i].y;

			geometry_msgs::msg::PoseStamped poseStamped;
			poseStamped.pose.position.x = way_points[i].y;
			poseStamped.pose.position.y = -way_points[i].x;
			poseStamped.pose.position.z = 0;
			rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
			poseStamped.header.stamp = t;
			poseStamped.header.frame_id = "abao";
			way_point_msg.poses.push_back(poseStamped);

			way_point_msg.header.frame_id = "abao";
			way_point_msg.header.stamp = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
			seq_writer.write(way_point_msg, RCUTILS_MS_TO_NS(last_ms), "way_point");
		}
		//way_point_msg.header.frame_id = "abao";
		//way_point_msg.header.stamp = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		//seq_writer.write(way_point_msg, RCUTILS_MS_TO_NS(last_ms), "way_point");
	}
	else if (type == ROS_GRID_DATA) {
		if (len <= 16) {
			return;
		}
			
		int size = len;
		char map_info[sizeof(grid_data_rosbag_t)];
		char* grid_map_data = (char*)malloc(size - sizeof(grid_data_rosbag_t));
		std::copy(buf, buf + sizeof(grid_data_rosbag_t), map_info);
		std::copy(buf + sizeof(grid_data_rosbag_t), buf + size, grid_map_data);

		grid_data_rosbag_t* grid_data = (grid_data_rosbag_t*)map_info;
		//printf("id: %d, h: %d, w: %d, x: %f, y: %f \n", grid_data->grid_id, grid_data->height, grid_data->width, grid_data->originx, grid_data->originy);
		grid_data->originx = grid_data->width - grid_data->originx;
		grid_data->originy = grid_data->height - grid_data->originy;
		{
			grid_map_t.originx = grid_data->originx;
			grid_map_t.originy = grid_data->originy;
			grid_map_t.width = grid_data->width;
			grid_map_t.height = grid_data->height;

			nav_msgs::msg::OccupancyGrid myMap;
			myMap.info.map_load_time;
			myMap.info.resolution = grid_data->resolution;
			//myMap.info.resolution = 1.0f / grid_data->resolution;//[m/cell]
			myMap.info.width = grid_data->width;
			myMap.info.height = grid_data->height;
			myMap.info.origin.position.x = -grid_data->originx * 0.05; //m
			myMap.info.origin.position.y = -grid_data->originy * 0.05; //m
			myMap.info.origin.position.z = 0.0;
			myMap.info.origin.orientation.x = 0.0;
			myMap.info.origin.orientation.y = 0.0;
			myMap.info.origin.orientation.z = 0.0;
			myMap.info.origin.orientation.w = 1.0;

			uint8_t* data = (uint8_t*)grid_map_data;

			//clean_region
			int x1 = grid_data->originx + clean_region.lt[1] / 0.05;
			int y1 = grid_data->originy - clean_region.lt[0] / 0.05;
			int x2 = grid_data->originx + clean_region.rb[1] / 0.05;
			int y2 = grid_data->originy - clean_region.rb[0] / 0.05;
			if (x1 < x2) {
				int tmp = x2;
				x2 = x1;
				x1 = tmp;
			}
			if (y1 < y2) {
				int tmp = y2;
				y2 = y1;
				y1 = tmp;
			}
			if (x1 >= 0 && y1 >= 0 && x2 >= 0 && y2 >= 0 && y1 <= grid_data->height && y2 <= grid_data->height && x1 <= grid_data->width && x2 <= grid_data->width) {
				for (int x = x1; x > x2; x--) {
					data[y1 * grid_data->width + x] = 0;
					data[y2 * grid_data->width + x] = 0;
				}
				for (int y = y1; y > y2; y--) {
					data[y * grid_data->width + x1] = 0;
					data[y * grid_data->width + x2] = 0;
				}
			}
			//coloring
			for (int y = 0; y < grid_data->height; ++y) {
				for (int x = 0; x < grid_data->width; ++x) {
					if (y * grid_data->width + x >= size - sizeof(grid_data_rosbag_t)) return;
					uint8_t src = data[y * grid_data->width + x];
					int8_t v = -1;
					if (src == 0) {  //clean_region
						v = 127;
						myMap.data.push_back(v);
						continue;
					}
					if (src == 1) {  //virtual wall
						v = -3;
						myMap.data.push_back(v);
						continue;
					}
					if (src == 2) {  //virtual wall extend
						v = -128;
						myMap.data.push_back(v);
						continue;
					}
					if (src & (1 << 1)) { //obstacle
						v = 85;
					}
					else if (src & (1 << 3)) { //cliff
						v = 70;
					}
					else if (src & (1 << 5)) { //edge_cleaned
						v = -80;
					}
					else if (src & (1 << 4)) { //path
						v = 40;
					}
					else if (src & (1 << 0)) { //free
						v = 0;
						if (~src & (1 << 7)) {
							v = 25;
						}
					}
					else if (src & (1 << 6)) { //cleaned_path
						v = -1;
					}
					else if (src & (1 << 7)) { //seal
						v = -1;
					}
					else {
						v = -128;
					}
					myMap.data.push_back(v);
				}
			}
			myMap.header.frame_id = "abao";
			myMap.header.stamp = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
			seq_writer.write(myMap, RCUTILS_MS_TO_NS(last_ms), "map");
		}
	}
	else if (type == ROS_LOG) {
		logData.data = buf;
		if (log_file_write)
			ofs << logData.data << std::endl;
		seq_writer.write(logData, RCUTILS_MS_TO_NS(last_ms), "log");
	}
	else if (type == ROS_CLEAN_REGION) {
		clean_region_t* tmp = (clean_region_t*)buf;
		//printf("%f, %f, %f, %f, id:%f\n", tmp->lt[0], tmp->lt[1], tmp->rb[0], tmp->rb[1], tmp->region_id);
		clean_region.lt[0] = tmp->lt[0];
		clean_region.lt[1] = tmp->lt[1];
		clean_region.rb[0] = tmp->rb[0];
		clean_region.rb[1] = tmp->rb[1];
	}
	else if (type == ROS_VIRTUAL_WALL) {
		virtual_wall_t* tmp = (virtual_wall_t*)buf;
		processing_vw_pz_data(tmp);
	}
	else if (type == ROS_DOCK_STARTUP_POSE) {
		robot_pos_t* tmp = (robot_pos_t*)buf;

		dock_startup_pose.x = tmp->x;
		dock_startup_pose.y = tmp->y;
		dock_startup_pose.theta = tmp->theta;
		dock_startup_pose.flag = TF_WRITE_NUMBER;
	}
	else if (type == ROS_DOCK_AHEAD_POSE) {
		robot_pos_t* tmp = (robot_pos_t*)buf;
		dock_ahead_pose.x = tmp->x;
		dock_ahead_pose.y = tmp->y;
		dock_ahead_pose.theta = tmp->theta;
		dock_ahead_pose.flag = TF_WRITE_NUMBER;
	}
	else if (type == ROS_ROOM_SEGMENT) {
		adbg_spec_t* tmp = (adbg_spec_t*)buf;
		room_polygon_t room_polygon = tmp->polygon;
		pose_t* points = room_polygon.points;

		//Path
		if (tmp->id >= 0) {
			nav_msgs::msg::Path room_segment;
			geometry_msgs::msg::PoseStamped point;
			point.pose.position.z = 0;
			if (room_polygon.n <= 32) {
				float first_point_x = points->x;
				float first_point_y = points->y;
				for (int i = 0; i < room_polygon.n; i++) {
					point.pose.position.x = points->y;
					point.pose.position.y = -points->x;
					room_segment.poses.push_back(point);
					points++;
				}
				point.pose.position.x = first_point_y;
				point.pose.position.y = -first_point_x;
				room_segment.poses.push_back(point);
			}
			rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
			room_segment.header.stamp = t;
			room_segment.header.frame_id = "abao";
			seq_writer.write(room_segment, RCUTILS_MS_TO_NS(last_ms), "room_segment" + std::to_string(tmp->id));
		}
	}
	else if (type == ROS_LINE_LASER) {
		float threshold = 0.0001;
		int point_num = 0;
		std::vector<AM_xyz> line_laser_obs;
		char buffer[184];
		memcpy(buffer, buf, 184);
		line_laser_obs_t* tmp = (line_laser_obs_t*)buffer;
		for (size_t i = 0; i < 15; i++) {
			if ((fabs(tmp->points[i].x) < threshold) && (fabs(tmp->points[i].y) < threshold)) continue;
			AM_xyz t;
			t.x = tmp->points[i].x;
			t.y = tmp->points[i].y;
			t.z = tmp->points[i].z;
			line_laser_obs.push_back(t);
			point_num++;
		}
		sensor_msgs::msg::PointCloud2 point_cloud;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		point_cloud.header.stamp = t;
		point_cloud.header.frame_id = "abao";
		point_cloud.height = 1;
		point_cloud.width = point_num;
		point_cloud.is_bigendian = false;
		point_cloud.is_dense = true;
		point_cloud.fields.resize(3);
		point_cloud.fields[0].name = "x";
		point_cloud.fields[0].offset = 0;
		point_cloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[0].count = 1;
		point_cloud.fields[1].name = "y";
		point_cloud.fields[1].offset = 4;
		point_cloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[1].count = 1;
		point_cloud.fields[2].name = "z";
		point_cloud.fields[2].offset = 8;
		point_cloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[2].count = 1;
		point_cloud.point_step = 12;
		point_cloud.row_step = point_cloud.point_step * point_cloud.width;
		point_cloud.data.resize(point_cloud.row_step);
		uint8_t* data = point_cloud.data.data();
		int offset = 0;
		for (auto obs : line_laser_obs) {
			float x, y;
			x = obs.y;
			y = -obs.x;
			float z = 0.01;
			std::memcpy(&data[offset], &x, sizeof(float)); offset += sizeof(float);
			std::memcpy(&data[offset], &y, sizeof(float)); offset += sizeof(float);
			std::memcpy(&data[offset], &z, sizeof(float)); offset += sizeof(float);
		}
		seq_writer.write(point_cloud, RCUTILS_MS_TO_NS(last_ms), "line_obs");

		visualization_msgs::msg::Marker line_laser_height;
		line_laser_height.ns = "height";
		line_laser_height.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
		line_laser_height.action = visualization_msgs::msg::Marker::ADD;
		line_laser_height.scale.x = 0.02;
		line_laser_height.scale.y = 0.02;
		line_laser_height.scale.z = 0.02;
		line_laser_height.color.r = 0.0;
		line_laser_height.color.g = 1.0;
		line_laser_height.color.b = 1.0;
		line_laser_height.color.a = 1.0;
		line_laser_height.pose.orientation.x = 0.0;
		line_laser_height.pose.orientation.y = 0.0;
		line_laser_height.pose.orientation.z = 0.0;
		line_laser_height.pose.orientation.w = 1.0;
		builtin_interfaces::msg::Duration lifetime;
		lifetime.sec = 0;
		lifetime.nanosec = 0;
		line_laser_height.lifetime = lifetime;
		line_laser_height.header.stamp = t;
		line_laser_height.header.frame_id = "abao";
		for (auto obs : line_laser_obs) {
			line_laser_height.id = line_laser_id++;
			line_laser_height.pose.position.x = obs.y - 0.004;
			line_laser_height.pose.position.y = -obs.x;
			line_laser_height.pose.position.z = 0.015;
			int height = static_cast<int>(obs.z * 1000);
			line_laser_height.text = std::to_string(height);
			seq_writer.write(line_laser_height, RCUTILS_MS_TO_NS(last_ms), "line_h");
		}
	}
	else if (type == ROS_LASER_OBSTACLES) {
		sensor_msgs::msg::PointCloud2 point_cloud;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		point_cloud.header.stamp = t;
		point_cloud.header.frame_id = "abao";
		point_cloud.height = 1;
		point_cloud.width = len / 8;
		point_cloud.is_bigendian = false;
		point_cloud.is_dense = true;
		point_cloud.fields.resize(3);
		point_cloud.fields[0].name = "x";
		point_cloud.fields[0].offset = 0;
		point_cloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[0].count = 1;
		point_cloud.fields[1].name = "y";
		point_cloud.fields[1].offset = 4;
		point_cloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[1].count = 1;
		point_cloud.fields[2].name = "z";
		point_cloud.fields[2].offset = 8;
		point_cloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
		point_cloud.fields[2].count = 1;
		point_cloud.point_step = 12;
		point_cloud.row_step = point_cloud.point_step * point_cloud.width;
		point_cloud.data.resize(point_cloud.row_step);
		uint8_t* data = point_cloud.data.data();
		int offset = 0;
		for (size_t i = 0; i < len; i = i + 8) {
			char buffer[8];
			memcpy(buffer, buf + i, 8);
			laser_obstacles_t* tmp = (laser_obstacles_t*)buffer;

			float x, y;
			x = (-tmp->x) * cos(fusion_pose.theta) - (-tmp->y) * sin(fusion_pose.theta);
			y = (-tmp->x) * sin(fusion_pose.theta) + (-tmp->y) * cos(fusion_pose.theta);
			x = x + fusion_pose.y;
			y = y - fusion_pose.x;
			float z = 0.01;

			std::memcpy(&data[offset], &x, sizeof(float)); offset += sizeof(float);
			std::memcpy(&data[offset], &y, sizeof(float)); offset += sizeof(float);
			std::memcpy(&data[offset], &z, sizeof(float)); offset += sizeof(float);
		}
		seq_writer.write(point_cloud, RCUTILS_MS_TO_NS(last_ms), "laser_obs");
	}
	else if (type == ROS_ESLAM_POSE) {
		robot_pos_t* tmp = (robot_pos_t*)buf;
		eslam_pose.x = tmp->x;
		eslam_pose.y = tmp->y;
		eslam_pose.theta = tmp->theta;

		tf2_msgs::msg::TFMessage tfmsg;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::TransformStamped tf;
		tf.header.frame_id = "abao";
		tf.header.stamp = t;
		tf.child_frame_id = "eslam";
		tf.transform.translation.x = tmp->y;
		tf.transform.translation.y = -tmp->x;
		tf.transform.translation.z = 0;
		tf2::Quaternion q;
		q.setRPY(0.0, 0.0, tmp->theta - 1.57);
		tf.transform.rotation.x = q.getX();
		tf.transform.rotation.y = q.getY();
		tf.transform.rotation.z = q.getZ();
		tf.transform.rotation.w = q.getW();
		tfmsg.transforms.push_back(tf);
		tf.child_frame_id = "eslam_or";
		tfmsg.transforms.push_back(tf);
		seq_writer.write(tfmsg, RCUTILS_MS_TO_NS(last_ms), "tf");
	}
	else if (type == ROS_HOSLAM_POSE) {
		robot_pos_t* tmp = (robot_pos_t*)buf;
		eslam_pose.x = tmp->x;
		eslam_pose.y = tmp->y;
		eslam_pose.theta = tmp->theta;
		tf2_msgs::msg::TFMessage tfmsg;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::TransformStamped tf;
		tf.header.frame_id = "abao";
		tf.header.stamp = t;
		tf.child_frame_id = "hoslam";
		tf.transform.translation.x = tmp->y;
		tf.transform.translation.y = -tmp->x;
		tf.transform.translation.z = 0;
		tf2::Quaternion q;
		q.setRPY(0.0, 0.0, tmp->theta - 1.57);
		tf.transform.rotation.x = q.getX();
		tf.transform.rotation.y = q.getY();
		tf.transform.rotation.z = q.getZ();
		tf.transform.rotation.w = q.getW();
		tfmsg.transforms.push_back(tf);
		tf.child_frame_id = "hoslam_or";
		tfmsg.transforms.push_back(tf);
		seq_writer.write(tfmsg, RCUTILS_MS_TO_NS(last_ms), "tf");
	}
	else if (type == ROS_EULER_ANGLE) {
		float* tmp = (float*)buf;
		rclcpp::Time t = rclcpp::Time(RCUTILS_MS_TO_NS(last_ms));
		geometry_msgs::msg::PointStamped vel;
		vel.point.x = tmp[0];
		vel.point.y = tmp[1];
		vel.point.z = tmp[2];
		vel.header.stamp = t;
		vel.header.frame_id = "abao";
		seq_writer.write(vel, RCUTILS_MS_TO_NS(last_ms), "euler_angle");
	}
}

// 从文件解析数据帧
void parseFramesFromFile(const std::string& filename, rosbag_callback_t callback) {
	std::ifstream file(filename, std::ios::binary);
	if (!file.is_open()) {
		std::cout << "Unable to open file." << std::endl;
		return;
	}

	std::streampos fsize = 0;
	std::streampos fstart_size = 0;
	fstart_size = file.tellg();
	file.seekg(0, std::ios::end);
	fsize = file.tellg() - fstart_size;
	file.seekg(0, std::ios::beg);
	int ftotal_size = fsize;
	std::chrono::steady_clock::time_point lastPrintTime = std::chrono::steady_clock::now();

	while (true) {
		// 读取标识头
		char header[4];
		if (!file.read(header, sizeof(header))) {
			// 无法读取标识头，可能已达到文件末尾
			for (int i = 0; i < 35; i++) {
				printf("\b");
			}
			printf("[-] Conversion progress: 100  %");
			break;
		}

		if (strcmp(header, "ROS") != 0) {
			file.seekg(-3, std::ios::cur);
			continue;
		}
		total++;
			
		int type;
		if (!file.read(reinterpret_cast<char*>(&type), sizeof(int))) {
			break;
		}
		if (strcmp(type2name(type).c_str(), "Unknown") == 0) {
			continue;
		}

		int len;
		if (!file.read(reinterpret_cast<char*>(&len), sizeof(len))) {
			break;
		}
		if (len > 512 && type != ROS_GRID_DATA) {
			continue;
		}

		unsigned int checksum = 0;
		// 读取校验和
		if (!file.read(reinterpret_cast<char*>(&checksum), sizeof(checksum))) {
			break;
		}

		// 读取帧的二进制数据
		int read_len = (len + 3) / 4 * 4;
		std::vector<char> data(read_len);
		if (!file.read(data.data(), read_len)) {
			break;
		}

		// 检查校验和是否匹配
		std::vector<unsigned char> un_data(data.begin(), data.end());
		unsigned int calculatedChecksum = std::accumulate(un_data.begin(), un_data.end(), 0);
		unsigned int calculatedChecksum1 = Checksum(data.data(), len);

		if (channerl_num.count(type2name(type)) > 0) 
			channerl_num[type2name(type)]++;
		else
			channerl_num[type2name(type)] = 1;

		if (calculatedChecksum1 != checksum) {
			errnum++;
			if (channerl_err.count(type2name(type)) > 0) {
				channerl_err[type2name(type)]++;
			}
			else {
				channerl_err[type2name(type)] = 1;
			}
			file.seekg(-static_cast<int>(len), std::ios::cur);
			continue; // 忽略损坏的数据帧并继续解析下一个
		}
		callback(type, data.data(), len);
		std::chrono::steady_clock::time_point currentTime = std::chrono::steady_clock::now();
		std::chrono::duration<double> elapsedSeconds = currentTime - lastPrintTime;
		if (elapsedSeconds.count() >= 0.3) {
			for (int i = 0; i < 34; i++) {
				printf("\b");
			}
			fsize = file.tellg() - fstart_size;
			printf("[%c] Conversion progress: %.2f %%", load_symbol[load_symbol_counter++ % 3], ((float)fsize / ftotal_size * 100));
			lastPrintTime = currentTime;
		}
	}
	file.close();
	return;
}

int main(int argc, char** argv)
{
	printf("Build time: %s, date: %s, VISION:%s\n\n", __TIME__, __DATE__, CONVERTER_TOOL_VERSION);

	HandlingParameter(argc, argv);
	init();

	for (auto it = file_type.begin(); it != file_type.end(); it++) {
		if (it->first == "debug" && it->second) {
			printf("\nConverting, please wait...\n");
			adebug_parse_file(argv[1], adebug_callback);
		}
		else if ((it->first == "rosbag" || it->first == "txt") && it->second) {
			parseFramesFromFile(argv[1], rosbag_callback);
			outputErrorMsg();
		}
	}

	seq_writer.create_metadata(output_path, bag_name, RCUTILS_MS_TO_NS(first_ms), RCUTILS_MS_TO_NS(last_ms - first_ms));
	seq_writer.close();

	std::cout << "end..." << std::endl;
	return 0;
}