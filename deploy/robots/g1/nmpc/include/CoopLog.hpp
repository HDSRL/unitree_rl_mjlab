#ifndef COOP_LOG_HPP
#define COOP_LOG_HPP

// CSV log of the cooperative NMPC loop, one row per NMPC step, in the layout that
// nmpc/matlab/plot_coop_nmpc_log.m reads (it rebuilds xlog, ulog, hlog, ... of the
// advisor's main_g1_coop_nmpc.m and calls plot_g1_results.m on them).
//
// Columns: t, ok, solve_ms, iters, x0..x65, u0..u35, h0..h(nh-1), gres, ref0..ref17,
//          then the extra columns given to open() (sim measurements, NaN in --ideal mode).
// The last row holds the final state with u = NaN (MATLAB's xlog has one column more than ulog).

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "coop_nmpc_params.hpp"

class CoopLog
{
private:
    std::ofstream file_;
    int nh_;
    int nExtra_;

public:
    CoopLog() : nh_(0), nExtra_(0) {}

    bool open(const std::string& path, int nh, const std::vector<std::string>& extraNames)
    {
        file_.open(path);
        if (!file_) {
            std::cerr << "CoopLog: cannot open " << path << std::endl;
            return false;
        }
        nh_ = nh;
        nExtra_ = static_cast<int>(extraNames.size());
        file_ << "t,ok,solve_ms,iters";
        for (int i = 0; i < COOP_NX; i++) file_ << ",x" << i;
        for (int i = 0; i < COOP_NU; i++) file_ << ",u" << i;
        for (int i = 0; i < nh_; i++) file_ << ",h" << i;
        file_ << ",gres";
        for (int i = 0; i < COOP_NREF; i++) file_ << ",ref" << i;
        for (const std::string& name : extraNames) file_ << "," << name;
        file_ << "\n";
        file_ << std::setprecision(10);
        return true;
    }

    // u == nullptr writes NaN inputs (final row). extra may be nullptr (all NaN).
    void write(double t, int ok, double solveMs, int iters, const double* x, const double* u,
               const double* h, double gres, const double* ref, const double* extra)
    {
        if (!file_.is_open()) return;
        const double nan = std::nan("");
        file_ << t << "," << ok << "," << solveMs << "," << iters;
        for (int i = 0; i < COOP_NX; i++) file_ << "," << x[i];
        for (int i = 0; i < COOP_NU; i++) file_ << "," << (u ? u[i] : nan);
        for (int i = 0; i < nh_; i++) file_ << "," << h[i];
        file_ << "," << gres;
        for (int i = 0; i < COOP_NREF; i++) file_ << "," << ref[i];
        for (int i = 0; i < nExtra_; i++) file_ << "," << (extra ? extra[i] : nan);
        file_ << "\n";
    }

    void close()
    {
        if (file_.is_open()) {
            file_.flush();
            file_.close();
        }
    }
};

#endif
