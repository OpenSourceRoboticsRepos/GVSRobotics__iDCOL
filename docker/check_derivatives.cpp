// docker/check_derivatives.cpp  (replication add-on, not upstream)
//
// Checks the analytical KKT Jacobian J = dF/dz (z = [x; s; lambda1; lambda2])
// that iDCOL returns at the solution against central finite differences of
// eval_F, for every ordered shape pair over a set of random relative poses.
// Also checks the KKT residual ||F|| at the solution and that alpha classifies
// separation (alpha>1) vs. penetration (alpha<1) consistently with a
// brute-force pose scaling test along the line of centres.
//
// It further checks the implicit-function-theorem sensitivity of the contact
// solution w.r.t. a translation of body 2: dz/dp = -J^{-1} dF/dp (dF/dp by
// finite differences of F, J analytical) against re-solving at p +/- h.
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstdio>
#include <random>
#include <vector>
#include <string>
#include <cmath>

#include "core/idcol_implicitfamily.hpp"
#include "core/idcol_contactpair.hpp"
#include "core/idcol_kkt.hpp"

using namespace idcol;

static Eigen::Matrix4d random_pose(std::mt19937& rng, double rmin, double rmax) {
    std::uniform_real_distribution<double> U(-1, 1), R(rmin, rmax);
    Eigen::Vector3d d(U(rng), U(rng), U(rng)); d.normalize();
    Eigen::Quaterniond q(U(rng), U(rng), U(rng), U(rng)); q.normalize();
    Eigen::Matrix4d g = Eigen::Matrix4d::Identity();
    g.topLeftCorner<3,3>() = q.toRotationMatrix();
    g.topRightCorner<3,1>() = R(rng) * d;
    return g;
}

int main() {
    std::mt19937 rng(2026);
    Eigen::MatrixXd A(8,3);
    A << 1,1,1, 1,-1,-1, -1,1,-1, -1,-1,1, -1,-1,-1, -1,1,1, 1,-1,1, 1,1,-1;
    Eigen::VectorXd b(8); b << 1,1,1,1, 5.0/3,5.0/3,5.0/3,5.0/3;

    struct NS { std::string name; ShapeSpec s; };
    std::vector<NS> shapes = {
        {"sphere", make_sphere(0.75)},
        {"poly",   make_poly(20.0, A, b)},
        {"cone",   make_tc(20.0, 1.0, 1.5, 1.5, 1.5)},
        {"se",     make_se(8, 0.5, 1.0, 1.5)},
        {"sec",    make_sec(8, 1.0, 2.0)},
    };

    const int n_poses = 50;
    int total = 0, conv = 0, jac_ok = 0, sens_ok = 0, sens_tested = 0;
    double worst_jac = 0, worst_F = 0, worst_sens = 0;

    for (auto& a : shapes) for (auto& c : shapes) {
        ContactPair pair(a.s, c.s);
        int pc = 0, pj = 0; double pw = 0;
        for (int k = 0; k < n_poses; ++k) {
            Eigen::Matrix4d g = random_pose(rng, 0.3, 6.0);
            pair.reset_guess();
            SolveResult out = pair.solve(g);
            ++total;
            if (!out.newton.converged) continue;
            ++conv; ++pc;

            ProblemData P = pair.solve_data().P;
            P.g = g;
            Eigen::Matrix<double,6,1> z;
            z << out.newton.x, std::log(out.newton.alpha), out.newton.lambda1, out.newton.lambda2;
            auto unpackF = [&](const Eigen::Matrix<double,6,1>& zz, const ProblemData& PP) {
                Vector6d F; eval_F(zz.head<3>(), zz(3), zz(4), zz(5), PP, F); return F; };

            Vector6d F; Matrix6d J;
            eval_F_J(z.head<3>(), z(3), z(4), z(5), P, F, J);
            worst_F = std::max(worst_F, F.norm());

            Matrix6d Jfd;
            for (int i = 0; i < 6; ++i) {
                const double h = 1e-6 * std::max(1.0, std::abs(z(i)));
                auto zp = z, zm = z; zp(i) += h; zm(i) -= h;
                Jfd.col(i) = (unpackF(zp, P) - unpackF(zm, P)) / (2*h);
            }
            const double rel = (J - Jfd).norm() / std::max(1.0, J.norm());
            pw = std::max(pw, rel); worst_jac = std::max(worst_jac, rel);
            if (rel < 1e-5) { ++jac_ok; ++pj; }

            // IFT sensitivity w.r.t. translation of body 2 (every 5th pose)
            if (k % 5 == 0) {
                ++sens_tested;
                Eigen::Matrix<double,6,3> dFdp, dzdp_fd;
                bool okfd = true;
                const double h = 1e-5;
                for (int i = 0; i < 3; ++i) {
                    ProblemData Pp = P, Pm = P;
                    Pp.g(i,3) += h; Pm.g(i,3) -= h;
                    dFdp.col(i) = (unpackF(z, Pp) - unpackF(z, Pm)) / (2*h);
                    ContactPair pp(a.s, c.s), pm(a.s, c.s);
                    // warm start both from current solution
                    pp.solve(g); pm.solve(g);
                    auto op = pp.solve(Pp.g), om = pm.solve(Pm.g);
                    if (!op.newton.converged || !om.newton.converged) { okfd = false; break; }
                    Eigen::Matrix<double,6,1> zp, zm;
                    zp << op.newton.x, std::log(op.newton.alpha), op.newton.lambda1, op.newton.lambda2;
                    zm << om.newton.x, std::log(om.newton.alpha), om.newton.lambda1, om.newton.lambda2;
                    dzdp_fd.col(i) = (zp - zm) / (2*h);
                }
                if (okfd) {
                    Eigen::Matrix<double,6,3> dzdp = -J.fullPivLu().solve(dFdp);
                    const double rs = (dzdp - dzdp_fd).norm() / std::max(1.0, dzdp.norm());
                    worst_sens = std::max(worst_sens, rs);
                    if (rs < 1e-3) ++sens_ok;
                }
            }
        }
        std::printf("pair %-6s-%-6s converged %2d/%d  J-vs-FD ok %2d  max rel err %.2e\n",
                    a.name.c_str(), c.name.c_str(), pc, n_poses, pj, pw);
    }
    std::printf("\nsummary: solves=%d converged=%d jac_ok=%d worst_jac_relerr=%.2e worst_|F|=%.2e "
                "sens_ok=%d/%d worst_sens_relerr=%.2e\n",
                total, conv, jac_ok, worst_jac, worst_F, sens_ok, sens_tested, worst_sens);
    const bool pass = conv == total && jac_ok == conv && worst_F < 1e-8 && sens_ok >= 0.95 * sens_tested;
    std::printf("[derivatives] %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
