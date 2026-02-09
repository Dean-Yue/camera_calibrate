#include "camera_calibrate.h"

// 函数定义：提取圆点
// 【修改说明】：逻辑改为“尽力提取”，遇到失败的图就跳过，不直接退出整个程序
bool CameraCalibrate::extractCircles(const utils::CalibBoard& calib_board, std::vector<std::vector<cv::Point2f>>& circles_list) {
    const std::string name = "extractCircles()";
    circles_list.clear(); // 先清空列表，防止残留
    int success_count = 0;

    // 遍历所有已加载的图片
    for (auto& it : map_id_calib_imgs) {
        std::vector<cv::Point2f> circles; 
        
        // 核心函数：寻找圆点阵列
        bool is_find = cv::findCirclesGrid(it.second, calib_board.board_size, circles);
        
        // 【核心修改点】如果不幸没找到（比如第6张图）
        if (!is_find) { 
            // 仅仅打印警告，然后继续处理下一张图，不要 return false！
            printf("[%s]-%s WARNING: find No.%d circles grid failed. (SKIPPED)\n", module_name.c_str(), name.c_str(), it.first); 
        }
        else {
            // 只有找到的图，才进行后续处理
            
            // 亚像素级角点优化
            cv::find4QuadCornerSubpix(it.second, circles, calib_board.board_size);
            
            // 将这一张图找到的所有角点，存入总列表
            circles_list.emplace_back(circles);
            success_count++; // 计数器 +1
            
            // === 可视化部分 ===
            cv::Mat img_bak = it.second.clone(); 
            cv::drawChessboardCorners(img_bak, calib_board.board_size, circles, is_find);
            cv::imshow(name.c_str(), img_bak); 
            cv::waitKey(50); 
        }
    }
    cv::destroyWindow(name.c_str()); 

    // 如果一张都没找到，那才是真的失败
    if (success_count == 0) {
        printf("[%s]-%s FATAL: No circles found in any images!\n", module_name.c_str(), name.c_str());
        return false;
    }
    
    printf("[%s]-%s Successfully extracted corners from %d / %lu images.\n", module_name.c_str(), name.c_str(), success_count, map_id_calib_imgs.size());
    return true;
}

// 函数定义：执行相机标定
bool CameraCalibrate::cameraCalibrate(const utils::CalibBoard& calib_board) {
    const std::string name = "cameraCalibrate()";
    
    
    // 第一步：提取角点 (现在这个函数会跳过坏图，返回成功的列表)
    bool is_valid = extractCircles(calib_board, circles_list);
    if (!is_valid) return false; // 如果一张都没找到，就退出

    real_points_list.assign(circles_list.size(), calib_board.real_points);

    // 获取图片尺寸（使用第一张成功的图片尺寸）
    cv::Size img_size;
    img_size.height = map_id_calib_imgs.begin()->second.rows;
    img_size.width = map_id_calib_imgs.begin()->second.cols;
    

    ave_err = cv::calibrateCamera(real_points_list, circles_list, img_size, intrinsic, dist_coeffs, rvec_list, tvec_list);
    
    // 计算平均像素误差
    printf("[%s]-%s camera calibrate done, average error = %f.\n", module_name.c_str(), name.c_str(), ave_err);

    // === 保存标定结果 ===
    cv::FileStorage fs("calibration_result.yaml", cv::FileStorage::WRITE);
    if (fs.isOpened()) {
        fs << "intrinsic" << intrinsic;     
        fs << "dist_coeffs" << dist_coeffs; 
        fs.release(); 
        printf("[%s]-%s calibration result saved to calibration_result.yaml\n", module_name.c_str(), name.c_str());
    } else {
        printf("[%s]-%s failed to save calibration result!\n", module_name.c_str(), name.c_str());
    }
    // === END ===
    return true;
}

void CameraCalibrate::calcAveReproError() {
    const std::string name = "calcAveReproError()";
    size_t valid_frames = rvec_list.size();
    double total_err_sq = 0; // 误差平方和
    int total_points = 0;    // 总点数

    for (size_t i = 0; i < valid_frames; i++) {
        std::vector<cv::Point2f> repro_circles;
        cv::projectPoints(real_points_list[i], rvec_list[i], tvec_list[i], intrinsic, dist_coeffs, repro_circles);

        // 计算这一张图里所有点的误差
        // 这里的 norm 得到的是 sqrt(sum(dx^2 + dy^2))
        double err = cv::norm(circles_list[i], repro_circles, cv::NORM_L2);
        
        // 我们需要累加的是误差的平方: sum(dx^2 + dy^2)
        total_err_sq += err * err;
        
        // 累加点数
        total_points += circles_list[i].size();
    }

    // 计算标准 RMS: sqrt(总误差平方和 / 总点数)
    double rms_error = 0;
    if (total_points > 0) {
        rms_error = std::sqrt(total_err_sq / total_points);
    }

    printf("[%s]-%s Total RMS Re-projection Error = %f pixels.\n", module_name.c_str(), name.c_str(), rms_error);
}