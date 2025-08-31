/**
 * @file
 * @brief  A class defining matrices for our templatized coords.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_COORD_MATRIX_H
#define CNGICUVC_COMMON_COORD_MATRIX_H


#include <common++/coord.h>
#include <common++/coordVector.h>
#include <common++/coordPose.h>

#include <boost/numeric/ublas/vector.hpp>
#include <boost/numeric/ublas/vector_proxy.hpp>
#include <boost/numeric/ublas/matrix.hpp>
#include <boost/numeric/ublas/triangular.hpp>
#include <boost/numeric/ublas/lu.hpp>
#include <boost/numeric/ublas/io.hpp>
#include <iostream>


namespace cngicuvc
{
namespace common
{


/**
 * @brief A class of 4x4 homogeneous matrices.
 *
 * The matrices are designed to be used in conjunction with the types of class
 * Coord, class CoordVector, class CoordSpherical and class CoordPose.
 * Homogeneous transformations with these matrices are the only way to
 * transform the geometric objects named above into a different coordinate
 * system. The matrices are defined to represent coordinate system.
 */
template<typename leftT, typename rightT>
class CoordMatrix
{
public:
	/**
	 * @brief Constructor.
	 *
	 * Create a unity matrix.
	 * @f$
	 * \begin{pmatrix}
	 *  1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \\
	 *  0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1
	 * \end{pmatrix}
	 * @f$
	 */
	CoordMatrix()
	{
		setUnity();
	}


	/**
	 * @brief Copy constructor.
	 *
	 * The copy constructor is defined only for matrices with the same left and
	 * right types.
	 *
	 * @param mat the matrix to copy
	 */
	CoordMatrix(const CoordMatrix &mat)
	{
		for (unsigned int row = 0; row < 4; row++) {
			for (unsigned int col = 0; col < 4; col++) {
				mElement[row][col] = mat[row][col];
			}
		}
	}


	/**
	 * @brief  Constructor from pose.
	 *
	 * The x, y, z values of the pose are used to initialize the translational
	 * part of the matrix. The Euler angles roll, pitch, yaw are used to
	 * initialize the rotational part of the matrix. This is implemented by
	 * a rotation about axis z (yaw angle), followed by axis y (pitch angle),
	 * followed by axis x (roll angle). The left type of the matrix is the
	 * type of the pose.
	 *
	 * @f$
	 * M = \text{Trans}(x,y,z)~\text{Rot}(z,yaw)~\text{Rot}(y,pitch)~\text{Rot}(x,roll)
	 * @f$
	 *
	 * @param  pose  the position and orientation
	 *
	 * @return the homogeneous transformation matrix
	 */
	CoordMatrix(const CoordPose<leftT> &pose)
	{
		// Conversion to matrix from RPY according to
		// Mc Kerrow: Introduction to robotics, Addison Wesley, 1995

		double sinRoll = sin(pose.roll * M_PI / 180.0);
		double sinPitch = sin(pose.pitch * M_PI / 180.0);
		double sinYaw = sin(pose.yaw * M_PI / 180.0);

		double cosRoll = cos(pose.roll * M_PI / 180.0);
		double cosPitch = cos(pose.pitch * M_PI / 180.0);
		double cosYaw = cos(pose.yaw * M_PI / 180.0);

		// normal axe column
		mElement[0][0] = cosYaw * cosPitch;
		mElement[1][0] = sinYaw * cosPitch;
		mElement[2][0] = -sinPitch;
		mElement[3][0] = 0;

		// orientation/open axe column
		mElement[0][1] = cosYaw * sinPitch * sinRoll - sinYaw * cosRoll;
		mElement[1][1] = sinYaw * sinPitch * sinRoll + cosYaw * cosRoll;
		mElement[2][1] = cosPitch * sinRoll;
		mElement[3][1] = 0;

		// approach axe column
		mElement[0][2] = cosYaw * sinPitch * cosRoll + sinYaw * sinRoll;
		mElement[1][2] = sinYaw * sinPitch * cosRoll - cosYaw * sinRoll;
		mElement[2][2] = cosPitch * cosRoll;
		mElement[3][2] = 0;

		// position column
		mElement[0][3] = pose.x;
		mElement[1][3] = pose.y;
		mElement[2][3] = pose.z;
		mElement[3][3] = 1;
	}


	/**
	 * @brief  Matrix assignment operator.
	 *
	 * The assignment is defined only if the left and right types are the same.
	 *
	 * @param  mat  the matrix to be assigned
	 *
	 * @return the result of the assignment
	 */
	CoordMatrix<leftT, rightT>& operator=(const CoordMatrix<leftT, rightT> &mat)
	{
		for (unsigned int row = 0; row < 4; row++) {
			for (unsigned int col = 0; col < 4; col++) {
				mElement[row][col] = mat[row][col];
			}
		}
		return *this;
	}


	/**
	 * @brief Set values to unity matrix.
	 *
	 * @f$
	 * \begin{pmatrix}
	 *  1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \\
	 *  0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1
	 * \end{pmatrix}
	 * @f$
	 */
	void setUnity()
	{
		for (unsigned int row = 0; row < 4; row++) {
			for (unsigned int col = 0; col < 4; col++) {
				mElement[row][col] =  0;
			}
			mElement[row][row] = 1;
		}
	}


	/**
	 * @brief Row access operator.
	 *
	 * @param row the number number of the row
	 *
	 * @return a row of modifiable elements
	 */
	double* operator [](unsigned row)
	{
		return mElement[row];
	}


	/**
	 * @brief Constant row access operator.
	 *
	 * @param row the number number of the row
	 *
	 * @return a row of non-modifiable elements
	 */
	const double* operator [](unsigned row) const
	{
		return mElement[row];
	}


	/**
	 * @brief  Matrix addition.
	 *
	 * The matrix addition is defined only for matrices with the same left and
	 * right types.
	 *
	 * @param  mat  the matrix to add
	 * @return the resulting CoordMatrix
	 */
	CoordMatrix<leftT, rightT> operator+(CoordMatrix<leftT, rightT> &mat) const
	{
		return CoordMatrix<leftT, rightT>(*this) += mat;
	}


	/**
	 * @brief  Fast custom method to calculate the inverse matrix.
	 *
	 * This method is to be used if the matrix is homogeneous
	 * and only consists of rotation and translation.
	 * The left and right type of the result matrix are switched.
	 *
	 * @return the inverse matrix
	 */
	CoordMatrix<rightT, leftT> homogeneousInverse() const
	{
		CoordMatrix<rightT, leftT> inverseMat;

		// Transpose rotation matrix.
		for (int row = 0; row < 3; ++row)
			for (int col = 0; col < 3; ++col)
				inverseMat[row][col] = (*this)[col][row];

		// Invert translation.
		for (int row = 0; row < 3; ++row)
			for (int row2 = 0; row2 < 3; ++row2)
				inverseMat[row2][3] -= ((*this)[row][3] * (*this)[row][row2]);

		return inverseMat;
	}


	/**
	 * @brief  General method to calculate the inverse matrix.
	 *
	 * If the matrix only consists of rotations and translations,
	 * homogeneousInverse() should be used instead for better performance.
	 * The left and right type of the result matrix are switched.
	 *
	 * @param[out]  invertible  If the matrix is singular, invertible is set
	 *              to false.
	 *
	 * @return      The inverse matrix, if the matrix is invertible. The
	 *              identity matrix is returned otherwise.
	 */
	CoordMatrix<rightT, leftT> inverse(bool &invertible) const
	{
		// Using ublas for general matrix inversion.
		// Uses lu_factorize and lu_substitute in uBLAS to invert a matrix.
		// See: http://www.crystalclearsoftware.com/cgi-bin/
		//             boost_wiki/wiki.pl?LU_Matrix_Inversion

		CoordMatrix<rightT, leftT> coordInverse;

		namespace ublas = boost::numeric::ublas;

		typedef ublas::permutation_matrix<std::size_t> pmatrix;

		// Create a working copy of the input.
		ublas::matrix<double> A(4,4);
		for (int row = 0; row < 4; ++row)
			for (int col = 0; col < 4; ++col)
				A(row,col) = (*this)[row][col];

		// Create a permutation matrix for the LU-factorization.
		pmatrix pm(A.size1());

		// Perform LU-factorization.
		const size_t res = ublas::lu_factorize(A,pm);
		if (res != 0) {
			invertible = false;
			return coordInverse;
		}
		invertible = true;

		// Create identity matrix of "inverse".
		ublas::matrix<double> inverseM(ublas::identity_matrix<double>(A.size1()));

		// Backsubstitute to get the inverse.
		ublas::lu_substitute(A, pm, inverseM);

		// Copy the inverse to return type.
		for (int row = 0; row < 4; ++row)
			for (int col = 0; col < 4; ++col)
				coordInverse[row][col] = inverseM(row,col);

		return coordInverse;
	}


	/**
	 * @brief  Matrix assignment by addition.
	 *
	 * Matrix assignment by addition is defined only for matrices with
	 * the same left and right types.
	 *
	 * @param  mat  the matrix to add
	 * @return the resulting CoordMatrix
	 */
	CoordMatrix<leftT, rightT>& operator+=(CoordMatrix<leftT, rightT> &mat)
	{
		for (int i = 0; i < 4; i++) {
			for (int j = 0; j < 4; j++) {
				(*this)[i][j] += mat[i][j];
			}
		}
		return *this;
	}


	/**
	 * @brief  Matrix multiplication.
	 *
	 * Matrix multiplication is defined only if rightT equals leftT of the
	 * other matrix. The left type of the result matrix is the left type
	 * of the left matrix. The right type of the result matrix is the right
	 * type of the right matrix.
	 *
	 * @param  other  the other matrix to be multiplied from the right
	 *
	 * @return the result matrix
	 */
	template<typename otherRightT>
	CoordMatrix<leftT, otherRightT> operator*(const CoordMatrix<rightT, otherRightT> &other) const
	{
		CoordMatrix<leftT, otherRightT> product;

		for (unsigned row = 0; row < 4; ++row) {
			for (unsigned col = 0; col < 4; ++col) {
				product[row][col] = 0;
				for (unsigned col2 = 0; col2 < 4; ++col2) {
					product[row][col] += mElement[row][col2] * other[col2][col];
				}
			}
		}
		return product;
	}


	/**
	 * @brief  Comparison operator.
	 *
	 * This operator is defined for matrices with equal left and right types.
	 *
	 * @param  other  the matrix to be compared
	 *
	 * @return whether the values are equal
	 */
	bool operator==(const CoordMatrix<leftT, rightT> &other) const
	{
		for (unsigned row = 0; row < 4; ++row) {
			for (unsigned col = 0; col < 4; ++col) {
				if (mElement[row][col] != other[row][col])
					return false;
			}
		}
		return true;
	}


	/**
	 * @brief  Comparison operator.
	 *
	 * This operator is defined for matrices with different types.
	 * A comparison of matrices with different types is defined to be false always.
	 *
	 * @param  other  the matrix to be compared
	 *
	 * @retval false  always
	 */
	template<typename otherLeftT, typename otherRightT>
	bool operator==(const CoordMatrix<otherLeftT, otherRightT> &other) const
	{
		(void)other;
		return false;
	}


	/**
	 * @brief  Comparison operator.
	 *
	 * @param  other  the matrix to be compared
	 *
	 * @retval false  if the matrices are equal
	 * @retval true  otherwise
	 */
	template<typename otherLeftT, typename otherRightT>
	bool operator!=(const CoordMatrix<otherLeftT, otherRightT> &other) const
	{
		return !(*this == other);
	}


	/**
	 * @brief Matrix-vector multiplication by conversion of vector to
	 *        homogeneous coordinates.
	 *
	 * To transform a 3-dimensional Cartesian vector with a 4x4 homogeneous
	 * matrix, the 3-dimensional Cartesian vector is extended with a fourth
	 * coordinate w = 1 to a vector in homogeneous coordinates.
	 *
	 * @f$
	 * \begin{pmatrix}
	 * x \\ y \\ z
	 * \end{pmatrix}
	 * \rightarrow
	 * \begin{pmatrix}
	 * x \\ y \\ z \\ w = 1
	 * \end{pmatrix}
	 * @f$
	 *
	 * After matrix-vector multiplication, the result is converted back to
	 * 3-dimensional Cartesian space.
	 *
	 * Matrix-vector multiplication is only allowed if the type of the vector
	 * equals the right type of the matrix. The type of the result vector is
	 * the left type of the matrix.
	 *
	 * @param  vector  the vector to be multiplied from the right
	 *
	 * @return the result vector of type leftT
	 */
	CoordVector<leftT> operator *(const CoordVector<rightT> &vector) const
	{
		// Internal type is another double vector to sum up correct for ints,
		// for doubles this is useless, but we do not want two versions of this method.

		CoordVector<double> vectorResult;

		for (unsigned irow = 0; irow < 3; ++irow) {
			for (unsigned icol = 0; icol < 3; ++icol) {
				vectorResult[irow] += (*this)[irow][icol] * vector[icol];
			}
			vectorResult[irow] += (*this)[irow][3];
		}

		CoordVector<leftT> vectorResultLefT;

		vectorResultLefT[0] = vectorResult[0];
		vectorResultLefT[1] = vectorResult[1];
		vectorResultLefT[2] = vectorResult[2];

		return vectorResultLefT;
	}


	/**
	 * @brief  Create a scaling transform.
	 *
	 * The scaling matrix is
	 * @f$
	 * \begin{pmatrix}
	 *  sx & 0 & 0 & 0 \\ 0 & sy & 0 & 0 \\
	 *  0 & 0 & sz & 0 \\ 0 & 0 & 0 & 1
	 * \end{pmatrix}
	 * @f$
	 *
	 * Scaling matrices are used to create coordinate systems with scaled axes.
	 *
	 * @param  sx  the scaling factor for the x component
	 * @param  sy  the scaling factor for the y component
	 * @param  sz  the scaling factor for the z component
	 *
	 * @return the scaling matrix
	 */
	static CoordMatrix<leftT, rightT> ScaleMatrix(double sx, double sy, double sz)
	{
		CoordMatrix<leftT, rightT> scalematrix;

		scalematrix[0][0] = sx;
		scalematrix[1][1] = sy;
		scalematrix[2][2] = sz;

		return scalematrix;
	}


	/**
	 * @brief  Create a rotation transform around the x axis.
	 *
	 * The rotation matrix is
	 * @f$
	 * \begin{pmatrix}
	 *  1 & 0 & 0 & 0 \\ 0 & \cos(\text{roll}) & -\sin(\text{roll}) & 0 \\
	 *  0 & \sin(\text{roll}) & \cos(\text{roll}) & 0 \\ 0 & 0 & 0 & 1
	  * \end{pmatrix}
	 * @f$
	 *
	 * @param  roll  the angle to rotate around the x axis
	 *
	 * @return the rotation matrix
	 */
	static CoordMatrix<leftT, rightT> RotX(double roll)
	{
		CoordMatrix<leftT, rightT> rotmatrix;

		double S = sin(roll * M_PI / 180.0);
		double C = cos(roll * M_PI / 180.0);

		rotmatrix[1][1] = C;
		rotmatrix[1][2] = -S;
		rotmatrix[2][1] = S;
		rotmatrix[2][2] = C;

		return rotmatrix;
	}


	/**
	 * @brief  Create a rotation transform around the y axis.
	 *
	 * The rotation matrix is
	 * @f$
	 * \begin{pmatrix}
	 *  \cos(\text{pitch}) & 0 & \sin(\text{pitch}) & 0 \\ 0 & 1 & 0 & 0 \\
	 *  -\sin(\text{pitch}) & 0 & \cos(\text{pitch}) & 0 \\ 0 & 0 & 0 & 1
	  * \end{pmatrix}
	 * @f$
	 *
	 * @param  pitch  the angle to rotate around the x axis
	 *
	 * @return the rotation matrix
	 */
	static CoordMatrix<leftT, rightT> RotY(double pitch)
	{
		CoordMatrix<leftT, rightT> rotmatrix;

		double S = sin(pitch * M_PI / 180.0);
		double C = cos(pitch * M_PI / 180.0);

		rotmatrix[0][0] = C;
		rotmatrix[0][2] = S;
		rotmatrix[2][0] = -S;
		rotmatrix[2][2] = C;

		return rotmatrix;
	}


	/**
	 * @brief  Create a rotation transform around the z axis.
	 *
	 * The rotation matrix is
	 * @f$
	 * \begin{pmatrix}
	 *  \cos(\text{yaw}) & -\sin(\text{yaw}) & 0 & 0\\
	 *  \sin(\text{yaw}) & \cos(\text{yaw})  & 0 & 0 \\
	 *  0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1
	  * \end{pmatrix}
	 * @f$
	 *
	 * @param  yaw  the angle to rotate around the x axis
	 *
	 * @return the rotation matrix
	 */
	static CoordMatrix<leftT, rightT> RotZ(double yaw)
	{
		CoordMatrix<leftT, rightT> rotmatrix;

		double S = sin(yaw * M_PI / 180.0);
		double C = cos(yaw * M_PI / 180.0);

		rotmatrix[0][0] = C;
		rotmatrix[0][1] = -S;
		rotmatrix[1][0] = S;
		rotmatrix[1][1] = C;

		return rotmatrix;
	}


	/**
	 * @brief  Create a translation transform.
	 *
	 * The translation matrix is
	 * @f$
	 * \begin{pmatrix}
	 *  1 & 0 & 0 & x \\
	 *  0 & 1 & 0 & y \\
	 *  0 & 0 & 1 & z \\
	 *  0 & 0 & 0 & 1
	  * \end{pmatrix}
	 * @f$
	 *
	 * @param  x  translational value along the x axis
	 * @param  y  translational value along the y axis
	 * @param  z  translational value along the z axis
	 *
	 * @return the translation matrix
	 */
	static CoordMatrix<leftT, rightT> Trans(leftT x, leftT y, leftT z)
	{
		CoordMatrix<leftT, rightT> matrix;

		matrix[0][3] = x;
		matrix[1][3] = y;
		matrix[2][3] = z;

		return matrix;
	}


	/**
	 * @brief  Calculate the transposed.
	 *
	 * @return The transposed matrix.
	 */
	CoordMatrix<leftT, rightT> transpose() const
	{
		CoordMatrix<leftT, rightT> transposed;

		for (unsigned int row = 0; row < 4; row++)
			for (unsigned int col = 0; col < 4; col++)
				transposed[row][col] = mElement[col][row];

		return transposed;
	}





private:
	/// The matrix elements.
	double mElement[4][4];
};


/**
 * @brief Standard stream output operator.
 *
 * @param os      the output stream
 * @param matrix  the matrix to print
 *
 * @return a reference to the output stream
 */
template<typename leftT, typename rightT>
std::ostream & operator <<(std::ostream &os, const CoordMatrix<leftT, rightT> &matrix)
{
	os << "[" ;
	for (unsigned i = 0; i < 4; i++) {
		if (i > 0)
			os << "; ";
		os << matrix[i][0];
		for (unsigned j = 1; j < 4; j++)
			os << ", " << matrix[i][j];
	}
	os << "]";

	return os;
}


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_COORD_MATRIX_H
