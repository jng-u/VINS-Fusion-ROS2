#ifndef EUCMCAM_H
#define EUCMCAM_H

#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <eigen3/Eigen/Dense>
#include <opencv2/core/core.hpp>

#include "Camera.h"

namespace camodocal
{

class EucmCamera: public Camera
{
public:
    class Parameters: public Camera::Parameters
    {
    public:
        Parameters()
         : Camera::Parameters(EUCM)
         , m_fx(0.0)
         , m_fy(0.0)
         , m_cx(0.0)
         , m_cy(0.0)
         , m_alpha(0.5)
         , m_beta(1.0)
        {
            m_nIntrinsics = 6;
        }

        Parameters(const std::string& cameraName,
                   int w, int h,
                   double fx, double fy,
                   double cx, double cy,
                   double alpha, double beta)
         : Camera::Parameters(EUCM, cameraName, w, h)
         , m_fx(fx)
         , m_fy(fy)
         , m_cx(cx)
         , m_cy(cy)
         , m_alpha(alpha)
         , m_beta(beta)
        {
            m_nIntrinsics = 6;
        }

        double& fx(void) { return m_fx; }
        double& fy(void) { return m_fy; }
        double& cx(void) { return m_cx; }
        double& cy(void) { return m_cy; }
        double& alpha(void) { return m_alpha; }
        double& beta(void) { return m_beta; }

        double fx(void) const { return m_fx; }
        double fy(void) const { return m_fy; }
        double cx(void) const { return m_cx; }
        double cy(void) const { return m_cy; }
        double alpha(void) const { return m_alpha; }
        double beta(void) const { return m_beta; }

        bool readFromYamlFile(const std::string& filename)
        {
            cv::FileStorage fs(filename, cv::FileStorage::READ);
            if (!fs.isOpened())
            {
                return false;
            }

            if (!fs["model_type"].isNone())
            {
                std::string sModelType;
                fs["model_type"] >> sModelType;
                if (sModelType != "EUCM" && sModelType != "eucm")
                {
                    return false;
                }
            }

            m_modelType = EUCM;
            m_nIntrinsics = 6;

            fs["camera_name"] >> m_cameraName;
            m_imageWidth = static_cast<int>(fs["image_width"]);
            m_imageHeight = static_cast<int>(fs["image_height"]);

            cv::FileNode proj = fs["projection_parameters"];
            m_fx = static_cast<double>(proj["fx"]);
            m_fy = static_cast<double>(proj["fy"]);
            m_cx = static_cast<double>(proj["cx"]);
            m_cy = static_cast<double>(proj["cy"]);
            m_alpha = static_cast<double>(proj["alpha"]);
            m_beta = static_cast<double>(proj["beta"]);
            return true;
        }

        void writeToYamlFile(const std::string& filename) const
        {
            cv::FileStorage fs(filename, cv::FileStorage::WRITE);
            fs << "model_type" << "EUCM";
            fs << "camera_name" << m_cameraName;
            fs << "image_width" << m_imageWidth;
            fs << "image_height" << m_imageHeight;

            fs << "projection_parameters";
            fs << "{" << "fx" << m_fx
                      << "fy" << m_fy
                      << "cx" << m_cx
                      << "cy" << m_cy
                      << "alpha" << m_alpha
                      << "beta" << m_beta << "}";
            fs.release();
        }

        Parameters& operator=(const Parameters& other)
        {
            if (this != &other)
            {
                m_modelType = other.m_modelType;
                m_nIntrinsics = other.m_nIntrinsics;
                m_cameraName = other.m_cameraName;
                m_imageWidth = other.m_imageWidth;
                m_imageHeight = other.m_imageHeight;
                m_fx = other.m_fx;
                m_fy = other.m_fy;
                m_cx = other.m_cx;
                m_cy = other.m_cy;
                m_alpha = other.m_alpha;
                m_beta = other.m_beta;
            }
            return *this;
        }

        friend std::ostream& operator<<(std::ostream& out, const Parameters& params)
        {
            out << "Camera Parameters:" << std::endl;
            out << "    model_type EUCM" << std::endl;
            out << "   camera_name " << params.m_cameraName << std::endl;
            out << "   image_width " << params.m_imageWidth << std::endl;
            out << "  image_height " << params.m_imageHeight << std::endl;
            out << "Projection Parameters" << std::endl;
            out << "            fx " << params.m_fx << std::endl
                << "            fy " << params.m_fy << std::endl
                << "            cx " << params.m_cx << std::endl
                << "            cy " << params.m_cy << std::endl
                << "         alpha " << params.m_alpha << std::endl
                << "          beta " << params.m_beta << std::endl;
            return out;
        }

    private:
        double m_fx;
        double m_fy;
        double m_cx;
        double m_cy;
        double m_alpha;
        double m_beta;
    };

    EucmCamera()
     : m_inv_fx(0.0)
     , m_inv_fy(0.0)
    {
    }

    EucmCamera(const std::string& cameraName,
            int imageWidth, int imageHeight,
            double fx, double fy,
            double cx, double cy,
            double alpha, double beta)
     : mParameters(cameraName, imageWidth, imageHeight, fx, fy, cx, cy, alpha, beta)
    {
        m_inv_fx = (mParameters.fx() != 0.0) ? 1.0 / mParameters.fx() : 0.0;
        m_inv_fy = (mParameters.fy() != 0.0) ? 1.0 / mParameters.fy() : 0.0;
    }

    explicit EucmCamera(const Parameters& params)
     : mParameters(params)
    {
        m_inv_fx = (mParameters.fx() != 0.0) ? 1.0 / mParameters.fx() : 0.0;
        m_inv_fy = (mParameters.fy() != 0.0) ? 1.0 / mParameters.fy() : 0.0;
    }

    Camera::ModelType modelType(void) const
    {
        return mParameters.modelType();
    }

    const std::string& cameraName(void) const
    {
        return mParameters.cameraName();
    }

    int imageWidth(void) const
    {
        return mParameters.imageWidth();
    }

    int imageHeight(void) const
    {
        return mParameters.imageHeight();
    }

    void estimateIntrinsics(const cv::Size&,
                            const std::vector<std::vector<cv::Point3f> >&,
                            const std::vector<std::vector<cv::Point2f> >&)
    {
        Parameters params = mParameters;
        params.cx() = static_cast<double>(params.imageWidth()) * 0.5;
        params.cy() = static_cast<double>(params.imageHeight()) * 0.5;
        if (params.fx() == 0.0)
        {
            params.fx() = static_cast<double>(params.imageWidth());
        }
        if (params.fy() == 0.0)
        {
            params.fy() = static_cast<double>(params.imageHeight());
        }
        setParameters(params);
    }

    void liftSphere(const Eigen::Vector2d& p, Eigen::Vector3d& P) const
    {
        liftProjective(p, P);
        P.normalize();
    }

    void liftProjective(const Eigen::Vector2d& p, Eigen::Vector3d& P) const
    {
        const double fx = mParameters.fx();
        const double fy = mParameters.fy();
        const double cx = mParameters.cx();
        const double cy = mParameters.cy();
        const double alpha = mParameters.alpha();
        const double beta = mParameters.beta();

        if (fx == 0.0 || fy == 0.0)
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            P << nan, nan, nan;
            return;
        }

        const double mx = (p(0) - cx) * m_inv_fx;
        const double my = (p(1) - cy) * m_inv_fy;
        const double r2 = mx * mx + my * my;

        const double tmp = 1.0 - (2.0 * alpha - 1.0) * beta * r2;
        if (tmp < 0.0)
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            P << nan, nan, nan;
            return;
        }

        const double denom = alpha * std::sqrt(tmp) + (1.0 - alpha);
        if (std::abs(denom) < 1.0e-12)
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            P << nan, nan, nan;
            return;
        }

        const double mz = (1.0 - beta * alpha * alpha * r2) / denom;
        if (std::abs(mz) < 1.0e-12)
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            P << nan, nan, nan;
            return;
        }

        P << mx / mz, my / mz, 1.0;
    }

    void spaceToPlane(const Eigen::Vector3d& P, Eigen::Vector2d& p) const
    {
        const double fx = mParameters.fx();
        const double fy = mParameters.fy();
        const double cx = mParameters.cx();
        const double cy = mParameters.cy();
        const double alpha = mParameters.alpha();
        const double beta = mParameters.beta();

        const double x = P(0);
        const double y = P(1);
        const double z = P(2);

        const double d = std::sqrt(beta * (x * x + y * y) + z * z);
        const double norm = alpha * d + (1.0 - alpha) * z;

        if (std::abs(norm) < 1.0e-12)
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            p << nan, nan;
            return;
        }

        p(0) = fx * (x / norm) + cx;
        p(1) = fy * (y / norm) + cy;
    }

    void undistToPlane(const Eigen::Vector2d& p_u, Eigen::Vector2d& p) const
    {
        const double x = p_u(0);
        const double y = p_u(1);
        const double alpha = mParameters.alpha();
        const double beta = mParameters.beta();

        const double d = std::sqrt(beta * (x * x + y * y) + 1.0);
        const double norm = alpha * d + (1.0 - alpha);

        if (std::abs(norm) < 1.0e-12)
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            p << nan, nan;
            return;
        }

        p(0) = mParameters.fx() * (x / norm) + mParameters.cx();
        p(1) = mParameters.fy() * (y / norm) + mParameters.cy();
    }

    template <typename T>
    static void spaceToPlane(const T* const params,
                             const T* const q, const T* const t,
                             const Eigen::Matrix<T, 3, 1>& P,
                             Eigen::Matrix<T, 2, 1>& p)
    {
        const Eigen::Quaternion<T> q_eig(q[3], q[0], q[1], q[2]);
        Eigen::Matrix<T, 3, 1> P_c = q_eig * P;
        P_c(0) += t[0];
        P_c(1) += t[1];
        P_c(2) += t[2];

        const T fx = params[0];
        const T fy = params[1];
        const T cx = params[2];
        const T cy = params[3];
        const T alpha = params[4];
        const T beta = params[5];

        const T d = sqrt(beta * (P_c(0) * P_c(0) + P_c(1) * P_c(1)) + P_c(2) * P_c(2));
        const T norm = alpha * d + (T(1.0) - alpha) * P_c(2);

        p(0) = fx * (P_c(0) / norm) + cx;
        p(1) = fy * (P_c(1) / norm) + cy;
    }

    cv::Mat initUndistortRectifyMap(cv::Mat& map1, cv::Mat& map2,
                                    float fx = -1.0f, float fy = -1.0f,
                                    cv::Size imageSize = cv::Size(0, 0),
                                    float cx = -1.0f, float cy = -1.0f,
                                    cv::Mat rmat = cv::Mat::eye(3, 3, CV_32F)) const
    {
        if (imageSize == cv::Size(0, 0))
        {
            imageSize = cv::Size(mParameters.imageWidth(), mParameters.imageHeight());
        }

        map1 = cv::Mat::zeros(imageSize.height, imageSize.width, CV_32F);
        map2 = cv::Mat::zeros(imageSize.height, imageSize.width, CV_32F);

        Eigen::Matrix3f R;
        for (int rr = 0; rr < 3; ++rr)
        {
            for (int cc = 0; cc < 3; ++cc)
            {
                R(rr, cc) = rmat.at<float>(rr, cc);
            }
        }
        const Eigen::Matrix3f R_inv = R.inverse();

        Eigen::Matrix3f K_rect = Eigen::Matrix3f::Identity();
        K_rect(0, 0) = (fx > 0.0f) ? fx : static_cast<float>(mParameters.fx());
        K_rect(1, 1) = (fy > 0.0f) ? fy : static_cast<float>(mParameters.fy());
        K_rect(0, 2) = (cx >= 0.0f) ? cx : static_cast<float>(imageSize.width) * 0.5f;
        K_rect(1, 2) = (cy >= 0.0f) ? cy : static_cast<float>(imageSize.height) * 0.5f;

        const Eigen::Matrix3f K_rect_inv = K_rect.inverse();

        for (int v = 0; v < imageSize.height; ++v)
        {
            for (int u = 0; u < imageSize.width; ++u)
            {
                Eigen::Vector3f x;
                x << static_cast<float>(u), static_cast<float>(v), 1.0f;
                const Eigen::Vector3f ray = R_inv * K_rect_inv * x;

                Eigen::Vector2d pd;
                spaceToPlane(ray.cast<double>(), pd);

                map1.at<float>(v, u) = static_cast<float>(pd(0));
                map2.at<float>(v, u) = static_cast<float>(pd(1));
            }
        }

        cv::Mat K_rect_cv = cv::Mat::eye(3, 3, CV_32F);
        for (int rr = 0; rr < 3; ++rr)
        {
            for (int cc = 0; cc < 3; ++cc)
            {
                K_rect_cv.at<float>(rr, cc) = K_rect(rr, cc);
            }
        }
        return K_rect_cv;
    }

    int parameterCount(void) const
    {
        return 6;
    }

    const Parameters& getParameters(void) const
    {
        return mParameters;
    }

    void setParameters(const Parameters& parameters)
    {
        mParameters = parameters;
        m_inv_fx = (mParameters.fx() != 0.0) ? 1.0 / mParameters.fx() : 0.0;
        m_inv_fy = (mParameters.fy() != 0.0) ? 1.0 / mParameters.fy() : 0.0;
    }

    void readParameters(const std::vector<double>& parameterVec)
    {
        if (static_cast<int>(parameterVec.size()) != parameterCount())
        {
            return;
        }

        Parameters params = mParameters;
        params.fx() = parameterVec.at(0);
        params.fy() = parameterVec.at(1);
        params.cx() = parameterVec.at(2);
        params.cy() = parameterVec.at(3);
        params.alpha() = parameterVec.at(4);
        params.beta() = parameterVec.at(5);
        setParameters(params);
    }

    void writeParameters(std::vector<double>& parameterVec) const
    {
        parameterVec.resize(parameterCount());
        parameterVec.at(0) = mParameters.fx();
        parameterVec.at(1) = mParameters.fy();
        parameterVec.at(2) = mParameters.cx();
        parameterVec.at(3) = mParameters.cy();
        parameterVec.at(4) = mParameters.alpha();
        parameterVec.at(5) = mParameters.beta();
    }

    void writeParametersToYamlFile(const std::string& filename) const
    {
        mParameters.writeToYamlFile(filename);
    }

    std::string parametersToString(void) const
    {
        std::ostringstream oss;
        oss << mParameters;
        return oss.str();
    }

private:
    Parameters mParameters;
    double m_inv_fx;
    double m_inv_fy;
};

typedef boost::shared_ptr<EucmCamera> EucmCameraPtr;
typedef boost::shared_ptr<const EucmCamera> EucmCameraConstPtr;

}

#endif
