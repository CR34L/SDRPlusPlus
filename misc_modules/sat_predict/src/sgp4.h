#pragma once
// Compact SGP4 (near-Earth only) propagator for the CR34L fork's satellite
// pass predictor. Based on the public SGP4 equations (Hoots/Roehrich Spacetrack
// Report #3, as refined by Vallado, WGS-72 constants). Near-Earth path only:
// orbital periods under 225 min, which covers all weather/APT/LRPT satellites.
// Deep-space (SDP4) is intentionally not implemented and flagged instead.
//
// Verified against the python "sgp4" 2.27 library (TEME position/velocity) and
// against "skyfield" (observer azimuth/elevation) for real NOAA and Meteor TLEs.

#include <cmath>
#include <cstring>
#include <cstdlib>
#include <string>

namespace sgp4 {

    static const double PI = 3.14159265358979323846;
    static const double TWOPI = 2.0 * PI;
    static const double DEG2RAD = PI / 180.0;

    // WGS-72 (the standard for SGP4)
    static const double MU = 398600.8;            // km^3/s^2
    static const double RE = 6378.135;            // km
    static const double XKE = 60.0 / std::sqrt(RE * RE * RE / MU);
    static const double TUMIN = 1.0 / XKE;
    static const double J2 = 0.001082616;
    static const double J3 = -0.00000253881;
    static const double J4 = -0.00000165597;
    static const double J3OJ2 = J3 / J2;

    struct Tle {
        char name[40] = {0};
        long satnum = 0;
        double epochJd = 0;      // Julian date of the element-set epoch (UTC)
        double bstar = 0;
        double inclo = 0;        // rad
        double nodeo = 0;        // rad
        double ecco = 0;
        double argpo = 0;        // rad
        double mo = 0;           // rad
        double no_kozai = 0;     // rad/min
        bool valid = false;
    };

    // day-of-year + fraction (year, ddd.fffff) -> Julian date (UTC)
    inline double jdFromEpoch(int year, double days) {
        int y = (year < 57) ? year + 2000 : year + 1900;
        // Jan 0.0 of year y as JD, then add the day-of-year
        int yy = y - 1;
        double jan0 = 1721424.5 + 365.0 * yy + std::floor(yy / 4.0)
                      - std::floor(yy / 100.0) + std::floor(yy / 400.0);
        return jan0 + days;
    }

    // parse a field like " 12345-3" into 0.12345e-3
    inline double parseExp(const char* s) {
        char buf[16];
        int j = 0;
        buf[j++] = '.';
        int i = 0;
        char sign = '+';
        if (s[0] == '-') { sign = '-'; i = 1; }
        else if (s[0] == '+' || s[0] == ' ') { i = 1; }
        for (; s[i] && s[i] != '-' && s[i] != '+'; i++) {
            if (s[i] != ' ') { buf[j++] = s[i]; }
        }
        buf[j] = 0;
        double mant = atof(buf);
        int ex = 0;
        if (s[i]) { ex = atoi(s + i); }
        double v = mant * std::pow(10.0, ex);
        return (sign == '-') ? -v : v;
    }

    inline double sub(const std::string& l, int a, int b) {
        return atof(l.substr(a, b - a).c_str());
    }

    // parse two TLE lines (optionally a name) into a Tle
    inline Tle parseTle(const std::string& name, const std::string& l1, const std::string& l2) {
        Tle t;
        if (l1.size() < 68 || l2.size() < 68) { return t; }
        if (l1[0] != '1' || l2[0] != '2') { return t; }
        strncpy(t.name, name.c_str(), sizeof(t.name) - 1);
        t.satnum = atol(l2.substr(2, 5).c_str());

        int epochyr = (int)sub(l1, 18, 20);
        double epochdays = sub(l1, 20, 32);
        t.epochJd = jdFromEpoch(epochyr, epochdays);

        char bstr[16];
        strncpy(bstr, l1.substr(53, 8).c_str(), 15); bstr[8] = 0;
        t.bstar = parseExp(bstr);

        t.inclo = sub(l2, 8, 16) * DEG2RAD;
        t.nodeo = sub(l2, 17, 25) * DEG2RAD;
        t.ecco = atof(("0." + l2.substr(26, 7)).c_str());
        t.argpo = sub(l2, 34, 42) * DEG2RAD;
        t.mo = sub(l2, 43, 51) * DEG2RAD;
        double nrev = sub(l2, 52, 63);            // rev/day
        t.no_kozai = nrev * TWOPI / 1440.0;       // rad/min
        t.valid = (t.no_kozai > 0.0);
        return t;
    }

    // propagator state
    struct Sgp4 {
        Tle tle;
        bool deepspace = false;
        bool ok = false;

        // recovered / derived
        double no = 0;          // rad/min (brouwer mean motion)
        double a = 0, ecco = 0, inclo = 0, argpo = 0, nodeo = 0, mo = 0, bstar = 0;
        double aodp = 0, xnodp = 0;
        double cosio = 0, sinio = 0, eta = 0;
        double c1 = 0, c4 = 0, c5 = 0;
        double x1mth2 = 0, x3thm1 = 0, x7thm1 = 0;
        double xmdot = 0, omgdot = 0, xnodot = 0, xnodcf = 0, t2cof = 0;
        double xlcof = 0, aycof = 0, delmo = 0, sinmo = 0, omgcof = 0, xmcof = 0;
        bool isimp = false;
        double d2 = 0, d3 = 0, d4 = 0, t3cof = 0, t4cof = 0, t5cof = 0;

        void init(const Tle& t) {
            tle = t;
            ok = false;
            deepspace = false;
            if (!t.valid) { return; }

            ecco = t.ecco; inclo = t.inclo; argpo = t.argpo;
            nodeo = t.nodeo; mo = t.mo; bstar = t.bstar;
            double no_kozai = t.no_kozai;

            // recover original mean motion (xnodp) and semimajor axis (aodp)
            cosio = std::cos(inclo);
            sinio = std::sin(inclo);
            double theta2 = cosio * cosio;
            x3thm1 = 3.0 * theta2 - 1.0;
            double eosq = ecco * ecco;
            double betao2 = 1.0 - eosq;
            double betao = std::sqrt(betao2);

            double a1 = std::pow(XKE / no_kozai, 2.0 / 3.0);
            double d1 = 0.75 * J2 * x3thm1 / (betao * betao2);
            double del_ = d1 / (a1 * a1);
            double adel = a1 * (1.0 - del_ * del_ - del_ * (1.0 / 3.0 + 134.0 * del_ * del_ / 81.0));
            del_ = d1 / (adel * adel);
            xnodp = no_kozai / (1.0 + del_);
            aodp = std::pow(XKE / xnodp, 2.0 / 3.0);
            no = xnodp;
            a = aodp;

            // deep space check
            if ((TWOPI / xnodp) >= 225.0) { deepspace = true; return; }

            isimp = false;
            if ((aodp * (1.0 - ecco) / 1.0) < (220.0 / RE + 1.0)) { isimp = true; }

            double s4 = 1.0 + 78.0 / RE;           // 78 km atmospheric shell baseline
            double qoms24 = std::pow((120.0 - 78.0) / RE, 4.0);
            double perige = (aodp * (1.0 - ecco) - 1.0) * RE;
            if (perige < 156.0) {
                s4 = perige - 78.0;
                if (perige < 98.0) { s4 = 20.0; }
                qoms24 = std::pow((120.0 - s4) / RE, 4.0);
                s4 = s4 / RE + 1.0;
            }

            double pinvsq = 1.0 / (aodp * aodp * betao2 * betao2);
            double tsi = 1.0 / (aodp - s4);
            eta = aodp * ecco * tsi;
            double etasq = eta * eta;
            double eeta = ecco * eta;
            double psisq = std::fabs(1.0 - etasq);
            double coef = qoms24 * std::pow(tsi, 4.0);
            double coef1 = coef / std::pow(psisq, 3.5);
            double c2 = coef1 * xnodp * (aodp * (1.0 + 1.5 * etasq + eeta * (4.0 + etasq))
                        + 0.375 * J2 * tsi / psisq * x3thm1 * (8.0 + 3.0 * etasq * (8.0 + etasq)));
            c1 = bstar * c2;

            double a3ovk2 = -2.0 * J3OJ2;  // = -J3/ck2 (ck2 = 0.5*J2)
            x1mth2 = 1.0 - theta2;
            c4 = 2.0 * xnodp * coef1 * aodp * betao2 *
                 (eta * (2.0 + 0.5 * etasq) + ecco * (0.5 + 2.0 * etasq)
                  - J2 * tsi / (aodp * psisq) *
                    (-3.0 * x3thm1 * (1.0 - 2.0 * eeta + etasq * (1.5 - 0.5 * eeta))
                     + 0.75 * x1mth2 * (2.0 * etasq - eeta * (1.0 + etasq)) * std::cos(2.0 * argpo)));
            c5 = 2.0 * coef1 * aodp * betao2 * (1.0 + 2.75 * (etasq + eeta) + eeta * etasq);

            double theta4 = theta2 * theta2;
            double temp1 = 1.5 * J2 * pinvsq * xnodp;
            double temp2 = 0.5 * temp1 * J2 * pinvsq;
            double temp3 = 1.25 * J4 * pinvsq * pinvsq * xnodp;
            xmdot = xnodp + 0.5 * temp1 * betao * x3thm1
                    + 0.0625 * temp2 * betao * (13.0 - 78.0 * theta2 + 137.0 * theta4);
            double x1m5th = 1.0 - 5.0 * theta2;
            omgdot = -0.5 * temp1 * x1m5th
                     + 0.0625 * temp2 * (7.0 - 114.0 * theta2 + 395.0 * theta4)
                     + temp3 * (3.0 - 36.0 * theta2 + 49.0 * theta4);
            double xhdot1 = -temp1 * cosio;
            xnodot = xhdot1 + (0.5 * temp2 * (4.0 - 19.0 * theta2)
                     + 2.0 * temp3 * (3.0 - 7.0 * theta2)) * cosio;
            // c3 and omgcof
            double c3 = 0.0;
            if (ecco > 1.0e-4) {
                c3 = coef * tsi * a3ovk2 * xnodp * sinio / ecco;
            }
            omgcof = bstar * c3 * std::cos(argpo);
            xmcof = 0.0;
            if (ecco > 1.0e-4) {
                xmcof = -(2.0 / 3.0) * coef * bstar / eeta;
            }
            xnodcf = 3.5 * betao2 * xhdot1 * c1;
            t2cof = 1.5 * c1;
            if (std::fabs(cosio + 1.0) > 1.5e-12) {
                xlcof = 0.125 * a3ovk2 * sinio * (3.0 + 5.0 * cosio) / (1.0 + cosio);
            } else {
                xlcof = 0.125 * a3ovk2 * sinio * (3.0 + 5.0 * cosio) / 1.5e-12;
            }
            aycof = 0.25 * a3ovk2 * sinio;
            delmo = std::pow(1.0 + eta * std::cos(mo), 3.0);
            sinmo = std::sin(mo);
            x7thm1 = 7.0 * theta2 - 1.0;

            if (!isimp) {
                double c1sq = c1 * c1;
                d2 = 4.0 * aodp * tsi * c1sq;
                double temp = d2 * tsi * c1 / 3.0;
                d3 = (17.0 * aodp + s4) * temp;
                d4 = 0.5 * temp * aodp * tsi * (221.0 * aodp + 31.0 * s4) * c1;
                t3cof = d2 + 2.0 * c1sq;
                t4cof = 0.25 * (3.0 * d3 + c1 * (12.0 * d2 + 10.0 * c1sq));
                t5cof = 0.2 * (3.0 * d4 + 12.0 * c1 * d3 + 6.0 * d2 * d2
                        + 15.0 * c1sq * (2.0 * d2 + c1sq));
            }
            ok = true;
        }

        // propagate tsince minutes from epoch. Returns false if deep-space/invalid.
        // r[3] in km (TEME), v[3] in km/s (TEME).
        bool propagate(double tsince, double r[3], double v[3]) {
            if (!ok) { return false; }

            double xmdf = mo + xmdot * tsince;
            double omgadf = argpo + omgdot * tsince;
            double xnoddf = nodeo + xnodot * tsince;
            double omega = omgadf;
            double xmp = xmdf;
            double tsq = tsince * tsince;
            double xnode = xnoddf + xnodcf * tsq;
            double tempa = 1.0 - c1 * tsince;
            double tempe = bstar * c4 * tsince;
            double templ = t2cof * tsq;

            if (!isimp) {
                double delomg = omgcof * tsince;
                double delm = xmcof * (std::pow(1.0 + eta * std::cos(xmdf), 3.0) - delmo);
                double temp = delomg + delm;
                xmp = xmdf + temp;
                omega = omgadf - temp;
                double tcube = tsq * tsince;
                double tfour = tsince * tcube;
                tempa = tempa - d2 * tsq - d3 * tcube - d4 * tfour;
                tempe = tempe + bstar * c5 * (std::sin(xmp) - sinmo);
                templ = templ + t3cof * tcube + tfour * (t4cof + tsince * t5cof);
            }

            double a_t = aodp * tempa * tempa;
            double e = ecco - tempe;
            if (e < 1.0e-6) { e = 1.0e-6; }
            if (e > 0.999999) { e = 0.999999; }
            double xl = xmp + omega + xnode + xnodp * templ;

            double beta = std::sqrt(1.0 - e * e);
            double xn = XKE / std::pow(a_t, 1.5);

            // long-period periodics
            double axn = e * std::cos(omega);
            double temp = 1.0 / (a_t * beta * beta);
            double xll = temp * xlcof * axn;
            double aynl = temp * aycof;
            double xlt = xl + xll;
            double ayn = e * std::sin(omega) + aynl;

            // solve Kepler's equation for (E + omega)
            double capu = std::fmod(xlt - xnode, TWOPI);
            if (capu < 0) { capu += TWOPI; }
            double epw = capu;
            double sinepw = 0, cosepw = 0;
            for (int i = 0; i < 10; i++) {
                sinepw = std::sin(epw);
                cosepw = std::cos(epw);
                double ecosE = axn * cosepw + ayn * sinepw;
                double esinE = axn * sinepw - ayn * cosepw;
                double f = capu - epw + esinE;
                double df = 1.0 - ecosE;
                double dpw = f / df;
                if (dpw > 0.95) dpw = 0.95;
                if (dpw < -0.95) dpw = -0.95;
                epw += dpw;
                if (std::fabs(dpw) < 1.0e-12) break;
            }

            double ecosE = axn * cosepw + ayn * sinepw;
            double esinE = axn * sinepw - ayn * cosepw;
            double elsq = axn * axn + ayn * ayn;
            double tempp = 1.0 - elsq;
            double pl = a_t * tempp;
            double rr = a_t * (1.0 - ecosE);
            double temp1 = 1.0 / rr;
            double rdot = XKE * std::sqrt(a_t) * esinE * temp1;
            double rfdot = XKE * std::sqrt(pl) * temp1;
            double temp2 = a_t * temp1;
            double betal = std::sqrt(tempp);
            double temp3 = 1.0 / (1.0 + betal);
            double cosu = temp2 * (cosepw - axn + ayn * esinE * temp3);
            double sinu = temp2 * (sinepw - ayn - axn * esinE * temp3);
            double u = std::atan2(sinu, cosu);
            if (u < 0) u += TWOPI;
            double sin2u = 2.0 * sinu * cosu;
            double cos2u = 2.0 * cosu * cosu - 1.0;
            double tp = 1.0 / pl;
            double temp11 = 0.5 * J2 * tp;
            double temp22 = temp11 * tp;

            // short-period periodics
            double rk = rr * (1.0 - 1.5 * temp22 * betal * x3thm1) + 0.5 * temp11 * x1mth2 * cos2u;
            double uk = u - 0.25 * temp22 * x7thm1 * sin2u;
            double xnodek = xnode + 1.5 * temp22 * cosio * sin2u;
            double xinck = inclo + 1.5 * temp22 * cosio * sinio * cos2u;
            double rdotk = rdot - xn * temp11 * x1mth2 * sin2u;
            double rfdotk = rfdot + xn * temp11 * (x1mth2 * cos2u + 1.5 * x3thm1);

            // orientation vectors
            double sinuk = std::sin(uk), cosuk = std::cos(uk);
            double sinik = std::sin(xinck), cosik = std::cos(xinck);
            double sinnok = std::sin(xnodek), cosnok = std::cos(xnodek);
            double xmx = -sinnok * cosik;
            double xmy = cosnok * cosik;
            double ux = xmx * sinuk + cosnok * cosuk;
            double uy = xmy * sinuk + sinnok * cosuk;
            double uz = sinik * sinuk;
            double vx = xmx * cosuk - cosnok * sinuk;
            double vy = xmy * cosuk - sinnok * sinuk;
            double vz = sinik * cosuk;

            r[0] = rk * ux * RE;
            r[1] = rk * uy * RE;
            r[2] = rk * uz * RE;
            // velocity in km/s. rdotk/rfdotk already carry the XKE factor (er/min),
            // so the scale to km/s is just RE/60 (er->km, min->s).
            double vkmpersec = RE / 60.0;
            v[0] = (rdotk * ux + rfdotk * vx) * vkmpersec;
            v[1] = (rdotk * uy + rfdotk * vy) * vkmpersec;
            v[2] = (rdotk * uz + rfdotk * vz) * vkmpersec;
            return true;
        }
    };

}
