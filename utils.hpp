#pragma once

#include <iostream>
#include <vector>
#include <fstream>
#include <string>
#include "opencv2/opencv.hpp"
#include "opencv2/core/core.hpp"
#include "opencv2/highgui/highgui.hpp"
#include "opencv2/imgproc.hpp"

namespace utils {

	// 定义一个结构体“CalibBoard”，用来保存标定板的物理参数
	struct CalibBoard {
		// 模块名称，主要用于打印日志时方便定位是哪个模块发出的信息
		const std::string module_name = "CalibBoard"; 
		
		// circle_rows: 标定板上圆点阵列的行数
		// circle_cols: 标定板上圆点阵列的列数
		int circle_rows, circle_cols; 
		
		// circle_dist: 两个圆心之间的实际物理距离（通常单位是毫米 mm 或米 m，取决于你输入的数值）
		double circle_dist; 
		
		// board_size: OpenCV 专用的尺寸类型，把行和列打包在一起，方便后续函数调用
		cv::Size board_size; // -- (rows, cols)
		
		// real_points: 这是一个容器，用来存放计算出来的“真实世界3D坐标”
		// 也就是标定板上每个点在理想空间中的 (x, y, z) 位置
		std::vector<cv::Point3f> real_points; 
		
		// 构造函数：在创建这个结构体时，初始化行数、列数、间距和尺寸
		CalibBoard(int r, int c, double cd) :
			circle_rows(r), circle_cols(c), circle_dist(cd), board_size(cv::Size(r, c)) {}
	};

	// 静态函数：根据标定板参数，计算每个圆点在“真实世界坐标系”下的位置
	// 返回值是一个包含所有 3D 点坐标的列表
	static std::vector<cv::Point3f> calcRealPoints(const CalibBoard& calib_board) {
		const std::string name = "calcRealPoints()"; // 当前函数名，用于日志
		std::vector<cv::Point3f> board_points;       // 创建一个空列表，准备存点
		
		// 双重循环：遍历标定板的每一行 (m)
		for (int m = 0; m < calib_board.circle_rows; m++) {
			// 遍历标定板的每一列 (n)
			for (int n = 0; n < calib_board.circle_cols; n++) {
				// 计算当前点 (n, m) 的物理坐标，并存入列表
				board_points.push_back(cv::Point3f(
					// X轴坐标计算：
					// (列号 n * 间距) - (总行数的一半 * 间距)
					// 目的：减去后面这项是为了把坐标原点 (0,0) 移到标定板的中心，而不是左上角
					(float)n * calib_board.circle_dist - (calib_board.circle_rows / 2 * calib_board.circle_dist),
					
					// Y轴坐标计算：
					// (行号 m * 间距) - (总列数的一半 * 间距)
					// 同理，也是为了让 Y 轴中心化
					(float)m * calib_board.circle_dist - (calib_board.circle_cols / 2 * calib_board.circle_dist),
					
					// Z轴坐标：
					// 因为标定板是一个平面，所有点的 Z 坐标都是 0
					0 
				));
			}
		}
		// 打印成功日志：告诉用户真实坐标已经算好了
		printf("[%s]-%s calculate real points in calib board coordinate done.\n", calib_board.module_name.c_str(), name.c_str());
		
		// 把算好的点返回出去
		return board_points; 
	}

	// 静态函数：批量加载图片
	// 参数 imgs: 引用传递，用来把读到的图片存进去（Key是索引，Value是图片矩阵）
	// 参数 path: 存放图片的文件夹路径
	// 参数 index: 图片编号计数器，引用传递，每读一张会自增
	static bool cvLoadImages(std::map<int, cv::Mat>& imgs, const std::string& path, const std::string& module_name, int& index) {
		const std::string name = "cvLoadImages()"; // 函数名，用于日志
		std::vector<std::string> img_list;         // 用于存放找到的所有图片文件的文件名
		
		// 核心功能：使用 OpenCV 的 glob 函数，自动搜索 path 路径下的所有文件，结果存入 img_list
		cv::glob(path, img_list); 
		
		// 遍历找到的每一个文件名
		for (auto& it : img_list) {
			// 读取图片：
			// 关键点：使用 cv::IMREAD_GRAYSCALE 以“灰度模式”读取
			// 因为标定只关心角点的几何位置（明暗对比），不需要彩色信息，灰度图处理更快且省内存
			cv::Mat img = cv::imread(it, cv::IMREAD_GRAYSCALE); 
			
			// 检查图片是否读取成功（如果长或宽 <=0 说明读取失败，可能是文件损坏）
			if (img.rows <= 0 || img.cols <= 0) {
				// 打印错误日志：哪张图读失败了
				printf("[%s]-%s load image %s failed.\n", module_name.c_str(), name.c_str(), it.c_str());
				return false; // 只要有一张失败，直接返回 false
			}
			
			// 将读好的图片插入到 map 容器中，Key 是当前的 index，Value 是图片数据
			// index++ 表示用完当前值后，index 自动加 1
			imgs.insert(std::pair<int, cv::Mat>(index++, img)); 
		}
		
		// 校验：检查读进内存的图片数量 (imgs.size) 是否等于找到的文件数量 (img_list.size)
		if (imgs.size() != img_list.size()) {
			// 如果数量对不上，打印警告
			printf("[%s]-%s only %lld/%lld images loaded.\n", module_name.c_str(), name.c_str(), imgs.size(), img_list.size());
			return false;
		}
		else {
			// 如果一切正常，打印成功日志，显示一共加载了多少张图
			printf("[%s]-%s %lld images successfully loaded.\n", module_name.c_str(), name.c_str(), imgs.size());
			return true; // 返回成功
		}
	}

} // -- namespace utils