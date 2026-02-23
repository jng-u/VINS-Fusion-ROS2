#include "camodocal/gpl/EigenQuaternionParameterization.h"

#include <cmath>

namespace camodocal
{

bool
EigenQuaternionParameterization::Plus(const double* x,
                                      const double* delta,
                                      double* x_plus_delta) const
{
    const double norm_delta =
        sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
    if (norm_delta > 0.0)
    {
        const double sin_delta_by_delta = (sin(norm_delta) / norm_delta);
        double q_delta[4];
        q_delta[0] = sin_delta_by_delta * delta[0];
        q_delta[1] = sin_delta_by_delta * delta[1];
        q_delta[2] = sin_delta_by_delta * delta[2];
        q_delta[3] = cos(norm_delta);
        EigenQuaternionProduct(q_delta, x, x_plus_delta);
    }
    else
    {
        for (int i = 0; i < 4; ++i)
        {
            x_plus_delta[i] = x[i];
        }
    }
    return true;
}

bool
EigenQuaternionParameterization::PlusJacobian(const double* x, double* jacobian) const
{
    jacobian[0] =  x[3]; jacobian[1]  =  x[2]; jacobian[2]  = -x[1];  // NOLINT
    jacobian[3] = -x[2]; jacobian[4]  =  x[3]; jacobian[5]  =  x[0];  // NOLINT
    jacobian[6] =  x[1]; jacobian[7]  = -x[0]; jacobian[8]  =  x[3];  // NOLINT
    jacobian[9] = -x[0]; jacobian[10] = -x[1]; jacobian[11] = -x[2];  // NOLINT
    return true;
}
bool
EigenQuaternionParameterization::Minus(const double* y,
                                       const double* x,
                                       double* y_minus_x) const
{
    // 1. x의 역행렬(켤레) 생성: x^{-1} = [-x_0, -x_1, -x_2, x_3]
    double x_inv[4] = {-x[0], -x[1], -x[2], x[3]};

    // 2. 기정의된 곱셈 함수 활용: dq = y * x^{-1}
    double dq[4];
    EigenQuaternionProduct(y, x_inv, dq);

    // 3. 최단 경로 회전 보장 (Shortest path)
    // w값이 음수일 경우 부호를 뒤집어 한 바퀴를 돌아가는 현상을 막습니다.
    if (dq[3] < 0.0)
    {
        dq[0] = -dq[0];
        dq[1] = -dq[1];
        dq[2] = -dq[2];
        dq[3] = -dq[3];
    }

    // 4. Quaternion to Rotation Vector (Log map)
    const double norm_dq_vec = sqrt(dq[0] * dq[0] + dq[1] * dq[1] + dq[2] * dq[2]);
    if (norm_dq_vec > 0.0)
    {
        // delta_theta는 회전 벡터의 크기를 의미
        const double delta_theta = atan2(norm_dq_vec, dq[3]);
        const double scale = delta_theta / norm_dq_vec;
        
        y_minus_x[0] = dq[0] * scale;
        y_minus_x[1] = dq[1] * scale;
        y_minus_x[2] = dq[2] * scale;
    }
    else
    {
        y_minus_x[0] = 0.0;
        y_minus_x[1] = 0.0;
        y_minus_x[2] = 0.0;
    }

    return true;
}

bool
EigenQuaternionParameterization::MinusJacobian(const double* x, double* jacobian) const
{
    jacobian[0]  =  x[3]; jacobian[1]  = -x[2]; jacobian[2]  =  x[1]; jacobian[3]  = -x[0]; // NOLINT
    jacobian[4]  =  x[2]; jacobian[5]  =  x[3]; jacobian[6]  = -x[0]; jacobian[7]  = -x[1]; // NOLINT
    jacobian[8]  = -x[1]; jacobian[9]  =  x[0]; jacobian[10] =  x[3]; jacobian[11] = -x[2]; // NOLINT

    return true;
}

// bool
// EigenQuaternionParameterization::ComputeJacobian(const double* x,
//                                                  double* jacobian) const
// {
//     jacobian[0] =  x[3]; jacobian[1]  =  x[2]; jacobian[2]  = -x[1];  // NOLINT
//     jacobian[3] = -x[2]; jacobian[4]  =  x[3]; jacobian[5]  =  x[0];  // NOLINT
//     jacobian[6] =  x[1]; jacobian[7] = -x[0]; jacobian[8] =  x[3];  // NOLINT
//     jacobian[9] = -x[0]; jacobian[10]  = -x[1]; jacobian[11]  = -x[2];  // NOLINT
//     return true;
// }

}
