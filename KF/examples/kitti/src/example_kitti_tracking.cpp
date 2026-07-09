#include <kalmancore/kitti/KittiLabelReader.hpp>
#include <kalmancore/KalmanFilter.hpp>
#include <iostream>
#include <iomanip>
#include <random>
#include <cmath>

struct config{
    std::string path = "data/kitti/label_02/0000.txt";
    std::string type = "Van";
    int trackId = 0;

    double dt = 0.1; // seconds
    double measStdDev = 0.5; // meters

    unsigned int seed = 42;
};

kalmancore::KalmanFilter buildFilter(const config& cfg, const std::vector<kalmancore::kitti::Observation>& track)
{
    // --- State transition (6x6) ---
    kalmancore::Matrix A = kalmancore::Matrix::Identity(6,6);
    A(0,3) = cfg.dt;
    A(1,4) = cfg.dt;
    A(2,5) = cfg.dt;

    kalmancore::Matrix B;   // No control input.

    // --- Measurement matrix (3x6): observe position only ---
    kalmancore::Matrix H = kalmancore::Matrix::Zero(3,6);
    H(0,0) = 1.0;
    H(1,1) = 1.0;
    H(2,2) = 1.0;
    
    kalmancore::Matrix Q = kalmancore::Matrix::Identity(6,6) * 1e-1;

    kalmancore::Matrix R = kalmancore::Matrix::Identity(3,3) * (cfg.measStdDev * cfg.measStdDev);

    kalmancore::Matrix P0 = kalmancore::Matrix::Identity(6,6) * 1.0;

    kalmancore::Vector x0 = kalmancore::Vector::Zero(6);
    x0(0) = track.front().x;
    x0(1) = track.front().y;
    x0(2) = track.front().z;

    return kalmancore::KalmanFilter(A, B, H, Q, R, P0, x0);
}


int main(){

    const auto cfg = config();

    const auto track = kalmancore::kitti::KittiLabelReader::readTrack(cfg.path, cfg.type, cfg.trackId);

    std::cerr << "Read " << track.size() << " observations for type=" << cfg.type
              << ", trackId=" << cfg.trackId << std::endl;

    kalmancore::KalmanFilter kf = buildFilter(cfg, track);

    double sumSqErrRaw    = 0.0;
    double sumSqErrFilter = 0.0;

    std::mt19937 rng(cfg.seed);
    std::normal_distribution<double> noise(0.0, cfg.measStdDev);


    std::cout << "k,true_x,true_y,true_z,"
                 "meas_x,meas_y,meas_z,"
                 "est_x,est_y,est_z,"
                 "est_vx,est_vy,est_vz\n";
    std::cout << std::fixed << std::setprecision(6);

    for (int i = 0; i < track.size(); ++i) {
        const double trueX = track[i].x;
        const double trueY = track[i].y;
        const double trueZ = track[i].z;

        // --- Simulated noisy measurement (independent per axis) ---
        const double measX = trueX + noise(rng);
        const double measY = trueY + noise(rng);
        const double measZ = trueZ + noise(rng);

        kf.predict();
        kalmancore::Vector z(3);
        z << measX, measY, measZ;
        kf.update(z);

        // --- Log --------------------------------------------------
        const auto& state = kf.getState();
        const double estX  = state(0);
        const double estY  = state(1);
        const double estZ  = state(2);
        const double estVx = state(3);
        const double estVy = state(4);
        const double estVz = state(5);

        std::cout << i     << ','
                    << trueX << ',' << trueY << ',' << trueZ << ','
                    << measX << ',' << measY << ',' << measZ << ','
                    << estX  << ',' << estY  << ',' << estZ  << ','
                    << estVx << ',' << estVy << ',' << estVz << '\n';

        const double dRawX = measX - trueX;
        const double dRawY = measY - trueY;
        const double dRawZ = measZ - trueZ;
        sumSqErrRaw += dRawX*dRawX + dRawY*dRawY + dRawZ*dRawZ;

        const double dEstX = estX - trueX;
        const double dEstY = estY - trueY;
        const double dEstZ = estZ - trueZ;
        sumSqErrFilter += dEstX*dEstX + dEstY*dEstY + dEstZ*dEstZ;
    }

    std::cout << " -------------------------- " <<  std::endl;

    const double rmseRaw    = std::sqrt(sumSqErrRaw    / track.size());
    const double rmseFilter = std::sqrt(sumSqErrFilter / track.size());
    const double improvement = 100.0 * (1.0 - rmseFilter / rmseRaw);
    std::cout << "RMSE (Raw):    " << rmseRaw    << std::endl;
    std::cout << "RMSE (Filter): " << rmseFilter << std::endl;
    std::cout << "Improvement:   " << improvement << " %" << std::endl;


    return EXIT_SUCCESS;
}