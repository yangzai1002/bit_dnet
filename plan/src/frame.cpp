#include <frame.h>

using namespace cngicuvc;

frame::frame():PI{3.14159265358}{}

frame::~frame() {}
/**
 * @brief: 由3000X3000坐标系转换到相对坐标系
 * @description: 
 * @param {int} a
 * @param {int} b
 * @param {float} &x
 * @param {float} &y
 * @return {*}
 */
void frame::sqToMeter(int a, int b, float &x, float &y) {

	y = -(a - 1500) * 0.02;
	x =  (b - 1000) * 0.02;
}
/**
 * @brief: 相对坐标系转换到3000X3000坐标系
 * @description: 
 * @param {double} x
 * @param {double} y
 * @param {int} &a
 * @param {int} &b
 * @return {*}
 */
void frame::meterToSq(double x, double y, int &a, int &b) {

	a = 1500.0 - y * 50.0;
	b = 1000.0 + x * 50.0;
}

/**
 * @brief: 
 * @description: 
 * @param {*}
 * @return {*}
 */
void frame::doRT2(int src_x, int src_y, int &dst_x, int &dst_y,
           double T_NEx_src, double T_NEy_src, double sin_src, double cos_src,
           double T_NEx_dst, double T_NEy_dst, double sin_dst, double cos_dst) {
	
	double T_NEx = T_NEx_dst - T_NEx_src;
	double T_NEy = T_NEy_dst - T_NEy_src;
	double Tx = 1500;
	double Ty = 1000;
	double UVx = src_x-Tx;
	double UVy = src_y-Ty;
	double NEx =  cos_src*UVx + sin_src*UVy;
	double NEy = -sin_src*UVx + cos_src*UVy;
	double NEx_ = NEx - T_NEx*50;
	double NEy_ = NEy - T_NEy*50;
	double UVx_ = cos_dst*NEx_ - sin_dst*NEy_;
	double UVy_ = sin_dst*NEx_ + cos_dst*NEy_;
	dst_x = (UVx_ + Tx);
	dst_y = (UVy_ + Ty);
}

/**
 * @brief: 东北天坐标系转换到3000X3000坐标系
 * @description: 
 * @param {double} x
 * @param {double} y
 * @param {double} x0
 * @param {double} y0
 * @param {double} azimuth
 * @return {*}
 */
CvPoint frame::enuToSq(double x, double y, double x0, double y0, double azimuth) {

	double dx = x - x0;
	double dy = y - y0;
	double cosa = cos(azimuth * PI / 180.0);
	double sina = sin(azimuth * PI / 180.0);
	double resultX = dx * cosa - dy * sina;
	double resultY = dx * sina + dy * cosa;
	int finalX = (int)(resultX * 50.0 + 1500.0);
	int finalY = (int)(resultY * 50.0 + 1000.0);
	//if(finalX < 0) finalX = 0;
	//else if(finalX > 2999) finalX = 2999;
	//if(finalY < 0) finalY = 0;
	//else if(finalY > 2999) finalY = 2999;
	CvPoint pt;
	pt.x = finalX;
	pt.y = finalY;
	return pt;
}

/**
 * @brief: 3000X3000坐标系转换到东北天坐标系
 * @description: 
 * @param {int} x
 * @param {int} y
 * @param {double} x0
 * @param {double} y0
 * @param {double} azimuth
 * @return {*}
 */
CvPoint2D64f frame::conv3000toENU(int x, int y, double x0, double y0, double azimuth )
{
	double resultX = (double(x) - 1500.0)/50.0;
	double resultY = (double(y) - 1000.0)/50.0;
	double cosa = cos(azimuth * PI / 180.0);
	double sina = sin(azimuth * PI / 180.0);
	double dx = resultX * cosa + resultY * sina;
	double dy = -resultX * sina + resultY * cosa;
	double finalX = dx + x0;
	double finalY = dy + y0;
	CvPoint2D64f pt;
	pt.x = finalX;
	pt.y = finalY;
	return pt;
}
