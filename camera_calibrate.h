#pragma once
#include "utils.hpp"

class CameraCalibrate {

public:

	const std::string module_name = "CameraCalibrate";

	CameraCalibrate() {};

	~CameraCalibrate() {};

	bool extractCircles(const utils::CalibBoard& calib_board, std::vector<std::vector<cv::Point2f>>& circles_list);

	bool cameraCalibrate(const utils::CalibBoard& calib_board);

	void calcAveReproError();

	std::map<int, cv::Mat> map_id_calib_imgs;

	cv::Mat intrinsic, dist_coeffs;

private:

	double ave_err = -1., ave_repro_err = -1.;

	std::vector<cv::Mat> rvec_list, tvec_list;

	std::vector<std::vector<cv::Point3f>> real_points_list;

	std::vector<std::vector<cv::Point2f>> circles_list;
};