#include "utils.hpp"
#include "camera_calibrate.h"

int main(int argc, char* argv[]) {

	// 0 -- init calib board info
	printf("=========== 0. init calib board ===========\n");
	utils::CalibBoard calib_board(7, 7, 10.);
	printf("[%s] board infomation:\n rows = %d\n cols = %d\n circle_size = %f\n board_size = (%d, %d)\n",
		calib_board.module_name.c_str(),
		calib_board.circle_rows,
		calib_board.circle_cols,
		calib_board.circle_dist,
		calib_board.board_size.height,
		calib_board.board_size.width);
	calib_board.real_points = utils::calcRealPoints(calib_board);

	// 1 -- camera calibrate
	printf("=========== 1. camera calibrate ===========\n");
	CameraCalibrate camera_calibrator;
	const std::string camera_calib_imgs_path = argv[1];
	int index = 1;
	if (!utils::cvLoadImages(camera_calibrator.map_id_calib_imgs, camera_calib_imgs_path, camera_calibrator.module_name, index)) { return -1; }
	else {
		camera_calibrator.cameraCalibrate(calib_board);
		camera_calibrator.calcAveReproError();
	}

	return 0;
}