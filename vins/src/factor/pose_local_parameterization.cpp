/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "pose_local_parameterization.h"

bool PoseLocalParameterization::Plus(const double *x, const double *delta, double *x_plus_delta) const
{
    Eigen::Map<const Eigen::Vector3d> _p(x);
    Eigen::Map<const Eigen::Quaterniond> _q(x + 3);

    Eigen::Map<const Eigen::Vector3d> dp(delta);

    Eigen::Quaterniond dq = Utility::deltaQ(Eigen::Map<const Eigen::Vector3d>(delta + 3));

    Eigen::Map<Eigen::Vector3d> p(x_plus_delta);
    Eigen::Map<Eigen::Quaterniond> q(x_plus_delta + 3);

    p = _p + dp;
    q = (_q * dq).normalized();

    return true;
}
bool PoseLocalParameterization::PlusJacobian(const double *x, double *jacobian) const
{
    Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> j(jacobian);
    j.topRows<6>().setIdentity();
    j.bottomRows<1>().setZero();

    return true;
}

bool PoseLocalParameterization::Minus(const double* y, const double* x, double* y_minus_x) const
{
    // x: 기준 상태 (Base state)
    // y: 비교할 목표 상태 (Target state)
    // y_minus_x: 결과 delta (y \ominus x)

    // 1. 메모리 맵핑 (Translation & Quaternion)
    Eigen::Map<const Eigen::Vector3d> p_y(y);
    Eigen::Map<const Eigen::Quaterniond> q_y(y + 3);

    Eigen::Map<const Eigen::Vector3d> p_x(x);
    Eigen::Map<const Eigen::Quaterniond> q_x(x + 3);

    Eigen::Map<Eigen::Vector3d> dp(y_minus_x);
    Eigen::Map<Eigen::Vector3d> dq_vec(y_minus_x + 3);

    // 2. Translation의 차이 계산
    dp = p_y - p_x;

    // 3. Rotation의 차이 계산 (delta q = x^-1 * y)
    // 단위 쿼터니언의 역행렬(inverse)은 켤레(conjugate)와 같습니다.
    Eigen::Quaterniond dq = q_x.conjugate() * q_y;

    // 쿼터니언은 q와 -q가 같은 회전을 의미하므로, 최단 경로를 위해 w를 양수로 맞춥니다.
    if (dq.w() < 0.0) {
        dq.coeffs() = -dq.coeffs();
    }

    // 4. Quaternion을 Rotation Vector (3차원)로 변환 (Log map)
    double norm_vec = dq.vec().norm();
    
    // 회전각이 너무 작아 0으로 나누어지는 것(Division by zero)을 방지
    if (norm_vec > 1e-6) {
        // 일반적인 경우: 2 * atan2(|vec|, w) * (vec / |vec|)
        dq_vec = 2.0 * std::atan2(norm_vec, dq.w()) * (dq.vec() / norm_vec);
    } else {
        // 작은 각도 근사 (Taylor expansion)
        // sin(theta/2) ~ theta/2 이므로 theta ~ 2 * vec
        dq_vec = 2.0 * dq.vec(); 
    }

    return true;
}
bool PoseLocalParameterization::MinusJacobian(const double *x, double *jacobian) const
{
    Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> j(jacobian);
    j.topRows<6>().setIdentity();
    j.bottomRows<1>().setZero();

    return true;
}

// bool PoseLocalParameterization::ComputeJacobian(const double *x, double *jacobian) const
// {
//     Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> j(jacobian);
//     j.topRows<6>().setIdentity();
//     j.bottomRows<1>().setZero();

//     return true;
// }
