// ============================================
// Multivariable Model Predictive Controller (MIMO MPC)
// for the Non-Isothermal Exothermic CSTR
//
// Controls both [q, Tc] simultaneously to track [CA_sp, T_sp]:
//   - Scaling & squaring Pade(1,1) exact discretization of CSTR Jacobian
//   - Closed-form nonlinear equilibrium target calculator (offset-free)
//   - Infinite-horizon 2x2 DARE terminal penalty LQR matrix
//   - Semenov cooling-headroom temperature funnel + soft runaway ceiling
//   - Innovation-filtered state + flux disturbance observer
//   - Move-blocked Sequential Quadratic Programming (Active-Set Box QP)
// ============================================

class CSTRMPC {
    constructor(opts = {}) {
        this.Ts = opts.Ts || 0.02;
        this.horizonSec = opts.horizonSec ?? 0.6;
        this.wT = opts.wT ?? 1.0;
        this.wCA = opts.wCA ?? 1.0;
        this.moveWeight = opts.moveWeight ?? 0.5;

        this.qMin = opts.qMin ?? 10;
        this.qMax = opts.qMax ?? 300;
        this.tcMin = opts.tcMin ?? 250;
        this.tcMax = opts.tcMax ?? 400;

        this.params = Object.assign({
            cain: 1.0, vol: 100, ti: 350, ua: 50000,
            k0: 7.2e10, eoverr: 8750, dhr: -50000, rho: 1000, cp: 0.239,
            ca0: 0.87725, t0: 324.475
        }, opts.params || {});

        // Normalization scales matched to physical operating ranges
        this.sT = 15.0;
        this.sCA = 0.25;
        this.sQ = 100.0;
        this.sTc = 40.0;

        this.reset(this.params.ca0, this.params.t0, opts.q0 ?? 100, opts.tc0 ?? 300);
    }

    setParams(params) {
        Object.assign(this.params, params);
        this._dareCache = null;
    }

    setTuning({ horizonSec, wT, wCA, moveWeight }) {
        if (horizonSec !== undefined) this.horizonSec = Math.max(0.4, Math.min(1.2, horizonSec));
        if (wT !== undefined) this.wT = Math.max(0.2, Math.min(5.0, wT));
        if (wCA !== undefined) this.wCA = Math.max(0.2, Math.min(5.0, wCA));
        if (moveWeight !== undefined) this.moveWeight = Math.max(0.1, Math.min(3.0, moveWeight));
        this._dareCache = null;
    }

    reset(CA, T, q, Tc) {
        const safeCA = Number.isFinite(CA) ? CA : this.params.ca0;
        const safeT = Number.isFinite(T) ? T : this.params.t0;
        const safeQ = Number.isFinite(q) ? q : 100;
        const safeTc = Number.isFinite(Tc) ? Tc : 300;
        this.xHat = [safeCA, safeT];
        this.dStep = [0, 0];
        this.eBar = [0, 0];
        this.uPrev = [
            Math.max(this.qMin, Math.min(this.qMax, safeQ)),
            Math.max(this.tcMin, Math.min(this.tcMax, safeTc))
        ];
        this.lastUSeq = null;
        this.prevTsp = null;
        this.prevCAsp = null;
        this.tRefFiltered = safeT;
        this.caRefFiltered = safeCA;
        this._dareCache = null;
    }

    derivs(CA, T, q, Tc, p = this.params) {
        const Ts = Math.max(T, 1e-6);
        const k = p.k0 * Math.exp(-p.eoverr / Ts);
        const dCA = (q / p.vol) * (p.cain - CA) - k * CA;
        const dT = (q / p.vol) * (p.ti - Ts)
                 - (p.dhr * k * CA) / (p.rho * p.cp)
                 + (p.ua * (Tc - Ts)) / (p.rho * p.cp * p.vol);
        return [dCA, dT];
    }

    stepModel(CA, T, q, Tc, Ts = this.Ts, p = this.params) {
        // Single 0.02 s RK4 step achieves ~1e-9 accuracy up to 390 K; subdivide when hot
        const nSub = T > 390 ? 4 : 1;
        const h = Ts / nSub;
        let c = CA, t = T;
        for (let i = 0; i < nSub; i++) {
            const a = this.derivs(c, t, q, Tc, p);
            const b = this.derivs(c + 0.5 * h * a[0], t + 0.5 * h * a[1], q, Tc, p);
            const d1 = this.derivs(c + 0.5 * h * b[0], t + 0.5 * h * b[1], q, Tc, p);
            const d2 = this.derivs(c + h * d1[0], t + h * d1[1], q, Tc, p);
            c += (h / 6) * (a[0] + 2 * b[0] + 2 * d1[0] + d2[0]);
            t += (h / 6) * (a[1] + 2 * b[1] + 2 * d1[1] + d2[1]);
        }
        return [
            Math.max(0, Math.min(5.0, c + this.dStep[0])),
            Math.max(200, Math.min(600, t + this.dStep[1]))
        ];
    }

    // Exact 2x2 discrete Jacobian (Ad, Bd) using scaling & squaring on Pade(1,1)
    linearizeStep(CA, T, q, Tc, Ts = this.Ts, p = this.params) {
        const temp = Math.max(T, 1e-6);
        const k = p.k0 * Math.exp(-p.eoverr / temp);
        const dk = k * (p.eoverr / (temp * temp));
        const rhoCp = p.rho * p.cp;
        const hCoeff = -p.dhr / rhoCp;
        const uaCoeff = p.ua / (rhoCp * p.vol);
        const qOverV = q / p.vol;

        const a00 = -qOverV - k;
        const a01 = -dk * CA;
        const a10 = hCoeff * k;
        const a11 = -qOverV + hCoeff * dk * CA - uaCoeff;

        const b00 = (p.cain - CA) / p.vol;
        const b10 = (p.ti - temp) / p.vol;
        const b11 = uaCoeff;

        const norm1 = Math.max(Math.abs(a00) + Math.abs(a10), Math.abs(a01) + Math.abs(a11)) * Ts;
        let s = 0, scale = 1;
        while (norm1 / scale > 0.25 && s < 6) {
            s++;
            scale *= 2;
        }
        const h = Ts / scale;
        const h2 = 0.5 * h;

        const m00 = 1 - h2 * a00, m01 = -h2 * a01;
        const m10 = -h2 * a10, m11 = 1 - h2 * a11;
        const det = m00 * m11 - m01 * m10;
        const invDet = Math.abs(det) > 1e-12 ? 1 / det : 1e12;

        const i00 = m11 * invDet, i01 = -m01 * invDet;
        const i10 = -m10 * invDet, i11 = m00 * invDet;

        const r00 = 1 + h2 * a00, r01 = h2 * a01;
        const r10 = h2 * a10, r11 = 1 + h2 * a11;

        let ad00 = i00 * r00 + i01 * r10;
        let ad01 = i00 * r01 + i01 * r11;
        let ad10 = i10 * r00 + i11 * r10;
        let ad11 = i10 * r01 + i11 * r11;

        const hb00 = h * b00, hb10 = h * b10, hb11 = h * b11;
        let bd00 = i00 * hb00 + i01 * hb10;
        let bd01 = i01 * hb11;
        let bd10 = i10 * hb00 + i11 * hb10;
        let bd11 = i11 * hb11;

        for (let kSq = 0; kSq < s; kSq++) {
            const p00 = 1 + ad00, p01 = ad01, p10 = ad10, p11 = 1 + ad11;
            const nb00 = p00 * bd00 + p01 * bd10;
            const nb01 = p00 * bd01 + p01 * bd11;
            const nb10 = p10 * bd00 + p11 * bd10;
            const nb11 = p10 * bd01 + p11 * bd11;
            bd00 = nb00; bd01 = nb01; bd10 = nb10; bd11 = nb11;

            const na00 = ad00 * ad00 + ad01 * ad10;
            const na01 = ad00 * ad01 + ad01 * ad11;
            const na10 = ad10 * ad00 + ad11 * ad10;
            const na11 = ad10 * ad01 + ad11 * ad11;
            ad00 = na00; ad01 = na01; ad10 = na10; ad11 = na11;
        }

        return { Ad: [[ad00, ad01], [ad10, ad11]], Bd: [[bd00, bd01], [bd10, bd11]] };
    }

    // Closed-form offset-free nonlinear steady-state equilibrium target (xStar, uStar)
    computeTarget(CAsp, Tsp) {
        const p = this.params;
        const rhoCp = p.rho * p.cp;
        const dDotCA = this.dStep[0] / this.Ts;
        const dDotT = this.dStep[1] / this.Ts;

        const Tstar = Math.max(250, Math.min(450, Tsp));
        let CAstar = Math.max(0.01, Math.min(p.cain - 0.005, CAsp));
        const k = p.k0 * Math.exp(-p.eoverr / Tstar);

        const denom = Math.max(1e-5, p.cain - CAstar);
        let qStar = p.vol * (k * CAstar - dDotCA) / denom;
        if (qStar < this.qMin || qStar > this.qMax) {
            qStar = Math.max(this.qMin, Math.min(this.qMax, qStar));
            CAstar = Math.max(0.005, Math.min(p.cain, (qStar / p.vol * p.cain + dDotCA) / (qStar / p.vol + k)));
        }

        const tcIdeal = Tstar - (rhoCp / p.ua) * (
            qStar * (p.ti - Tstar)
            - (p.dhr / rhoCp) * p.vol * k * CAstar
            + p.vol * dDotT
        );
        const tcStar = Math.max(this.tcMin, Math.min(this.tcMax, tcIdeal));
        return { xStar: [CAstar, Tstar], uStar: [qStar, tcStar] };
    }

    // Semenov cooling-headroom intermediate ceiling when reactant inventory exceeds CAstar
    computeSafeTempEnvelope(CA, CAstar, Tstar) {
        const p = this.params;
        const excessCA = CA - (CAstar + 0.04);
        if (p.dhr >= 0 || excessCA <= 0 || CA <= 0.01) return Tstar;

        const rhoCp = p.rho * p.cp;
        const hCoeff = -p.dhr / rhoCp;
        const uaCoeff = p.ua / (rhoCp * p.vol);
        const availCool = uaCoeff * Math.max(20, Tstar - this.tcMin) + (this.qMax / p.vol) * Math.max(0, Tstar - p.ti);
        const maxSafeK = (0.76 * availCool) / Math.max(1e-6, hCoeff * CA);
        if (maxSafeK <= 0) return Tstar;
        const Tsaf = p.eoverr / Math.max(1e-3, Math.log(p.k0 / maxSafeK));
        const blend = Math.min(1.0, excessCA / 0.12);
        const capped = Math.max(280, Math.min(Tstar, Tsaf));
        return Tstar * (1 - blend) + capped * blend;
    }

    getTerminalDARE(xStar, uStar, qCaW, qTW, rQW, rTcW) {
        const c = this._dareCache;
        if (c &&
            Math.abs(c.ca - xStar[0]) < 1e-3 &&
            Math.abs(c.t - xStar[1]) < 0.05 &&
            Math.abs(c.q - uStar[0]) < 0.2 &&
            Math.abs(c.tc - uStar[1]) < 0.1) {
            return c.P;
        }
        const linGoal = this.linearizeStep(xStar[0], xStar[1], uStar[0], uStar[1]);
        const Ad = linGoal.Ad, Bd = linGoal.Bd;
        const rQ = rQW * 0.25 + 0.002 / (this.sQ * this.sQ);
        const rTc = rTcW * 0.25 + 0.002 / (this.sTc * this.sTc);

        let P00 = qCaW * 5, P01 = 0, P11 = qTW * 5;
        const a00 = Ad[0][0], a01 = Ad[0][1], a10 = Ad[1][0], a11 = Ad[1][1];
        const b00 = Bd[0][0], b01 = Bd[0][1], b10 = Bd[1][0], b11 = Bd[1][1];

        for (let iter = 0; iter < 120; iter++) {
            const pa00 = P00 * a00 + P01 * a10, pa01 = P00 * a01 + P01 * a11;
            const pa10 = P01 * a00 + P11 * a10, pa11 = P01 * a01 + P11 * a11;
            const pb00 = P00 * b00 + P01 * b10, pb01 = P00 * b01 + P01 * b11;
            const pb10 = P01 * b00 + P11 * b10, pb11 = P01 * b01 + P11 * b11;

            const g00 = rQ + b00 * pb00 + b10 * pb10;
            const g01 = b00 * pb01 + b10 * pb11;
            const g11 = rTc + b01 * pb01 + b11 * pb11;
            const detG = Math.max(1e-12, g00 * g11 - g01 * g01);
            const gi00 = g11 / detG, gi01 = -g01 / detG, gi11 = g00 / detG;

            const f00 = b00 * pa00 + b10 * pa10, f01 = b00 * pa01 + b10 * pa11;
            const f10 = b01 * pa00 + b11 * pa10, f11 = b01 * pa01 + b11 * pa11;

            const k00 = gi00 * f00 + gi01 * f10, k01 = gi00 * f01 + gi01 * f11;
            const k10 = gi01 * f00 + gi11 * f10, k11 = gi01 * f01 + gi11 * f11;

            const n00 = qCaW + (a00 * pa00 + a10 * pa10) - (f00 * k00 + f10 * k10);
            const n01 = 0.5 * ((a00 * pa01 + a10 * pa11 - (f00 * k01 + f10 * k11)) + (a01 * pa00 + a11 * pa10 - (f01 * k00 + f11 * k10)));
            const n11 = qTW + (a01 * pa01 + a11 * pa11) - (f01 * k01 + f11 * k11);

            if (Math.abs(n00 - P00) + Math.abs(n01 - P01) + Math.abs(n11 - P11) < 1e-8) {
                P00 = n00; P01 = n01; P11 = n11;
                break;
            }
            P00 = n00; P01 = n01; P11 = n11;
        }
        const P = [[P00, P01], [P01, P11]];
        this._dareCache = { ca: xStar[0], t: xStar[1], q: uStar[0], tc: uStar[1], P };
        return P;
    }

    buildBlocks(Np) {
        const blocks = [];
        let start = 0;
        while (start < Np && start < 4) {
            blocks.push({ start, end: start + 1 });
            start += 1;
        }
        while (start < Np && start < 12) {
            const end = Math.min(Np, start + 2);
            blocks.push({ start, end });
            start = end;
        }
        while (start < Np) {
            const end = Math.min(Np, start + 4);
            blocks.push({ start, end });
            start = end;
        }
        return blocks;
    }

    solveBoxQP(H, g, lb, ub) {
        const n = g.length;
        const z = new Float64Array(n);
        for (let i = 0; i < n; i++) z[i] = Math.max(lb[i], Math.min(ub[i], 0));
        const grad = new Float64Array(n);

        for (let outer = 0; outer < 8; outer++) {
            for (let sweep = 0; sweep < 6; sweep++) {
                let maxMove = 0;
                for (let i = 0; i < n; i++) {
                    const row = H[i];
                    let sum = g[i];
                    for (let j = 0; j < n; j++) {
                        if (j !== i) sum += row[j] * z[j];
                    }
                    const ziNew = Math.max(lb[i], Math.min(ub[i], -sum / row[i]));
                    const d = Math.abs(ziNew - z[i]);
                    if (d > maxMove) maxMove = d;
                    z[i] = ziNew;
                }
                if (maxMove < 1e-6) break;
            }

            const free = [];
            for (let i = 0; i < n; i++) {
                const row = H[i];
                let gi = g[i];
                for (let j = 0; j < n; j++) gi += row[j] * z[j];
                grad[i] = gi;
                const atLo = z[i] <= lb[i] + 1e-9 && gi >= -1e-7;
                const atHi = z[i] >= ub[i] - 1e-9 && gi <= 1e-7;
                if (!atLo && !atHi) free.push(i);
            }

            const nf = free.length;
            if (nf === 0) break;

            const A = new Array(nf);
            const rhs = new Float64Array(nf);
            for (let i = 0; i < nf; i++) {
                const fi = free[i];
                const row = new Float64Array(nf);
                for (let j = 0; j < nf; j++) row[j] = H[fi][free[j]];
                A[i] = row;
                rhs[i] = -grad[fi];
            }
            for (let k = 0; k < nf; k++) {
                const piv = A[k][k] + 1e-12;
                for (let i = k + 1; i < nf; i++) {
                    const f = A[i][k] / piv;
                    if (f === 0) continue;
                    const rowI = A[i], rowK = A[k];
                    for (let j = k + 1; j < nf; j++) rowI[j] -= f * rowK[j];
                    rhs[i] -= f * rhs[k];
                }
            }
            const dFree = new Float64Array(nf);
            for (let i = nf - 1; i >= 0; i--) {
                let s = rhs[i];
                const rowI = A[i];
                for (let j = i + 1; j < nf; j++) s -= rowI[j] * dFree[j];
                dFree[i] = s / (rowI[i] + 1e-12);
            }

            let alpha = 1.0, hitBound = false;
            for (let i = 0; i < nf; i++) {
                const fi = free[i], di = dFree[i];
                if (di < -1e-12) {
                    const a = (lb[fi] - z[fi]) / di;
                    if (a < alpha) { alpha = Math.max(0, a); hitBound = true; }
                } else if (di > 1e-12) {
                    const a = (ub[fi] - z[fi]) / di;
                    if (a < alpha) { alpha = Math.max(0, a); hitBound = true; }
                }
            }
            let normStep = 0;
            for (let i = 0; i < nf; i++) {
                const fi = free[i], step = alpha * dFree[i];
                z[fi] = Math.max(lb[fi], Math.min(ub[fi], z[fi] + step));
                normStep += Math.abs(step);
            }
            if (!hitBound && normStep < 1e-7) break;
        }
        return z;
    }

    update(CAmeas, Tmeas, CAsp, Tsp) {
        // 1. State + fast damped disturbance observer
        const pred = this.stepModel(this.xHat[0], this.xHat[1], this.uPrev[0], this.uPrev[1]);
        const eCA = Math.max(-0.5, Math.min(0.5, CAmeas - pred[0]));
        const eT = Math.max(-25.0, Math.min(25.0, Tmeas - pred[1]));
        const LxCA = 0.25, LxT = 0.36;
        this.eBar[0] = 0.70 * this.eBar[0] + 0.30 * eCA;
        this.eBar[1] = 0.70 * this.eBar[1] + 0.30 * eT;
        const LdCA = 0.016, LdT = 0.012;

        this.xHat[0] = Math.max(0, Math.min(5.0, pred[0] + LxCA * eCA));
        this.xHat[1] = Math.max(200, Math.min(600, pred[1] + LxT * eT));
        this.dStep[0] = Math.max(-0.08, Math.min(0.08, this.dStep[0] + LdCA * this.eBar[0]));
        this.dStep[1] = Math.max(-4.0, Math.min(4.0, this.dStep[1] + LdT * this.eBar[1]));

        // 2. Equilibrium Target + Reaction-Inventory Safe Funnel
        const target = this.computeTarget(CAsp, Tsp);
        const xStar = target.xStar;
        const uStar = target.uStar;

        if (this.prevTsp === null || Math.abs(Tsp - this.prevTsp) > 0.1) {
            this.tRefFiltered = this.xHat[1];
            this.prevTsp = Tsp;
        }
        if (this.prevCAsp === null || Math.abs(CAsp - this.prevCAsp) > 0.01) {
            this.caRefFiltered = this.xHat[0];
            this.prevCAsp = CAsp;
        }

        const safeTGoal = this.computeSafeTempEnvelope(this.xHat[0], xStar[0], xStar[1]);
        const refTauT = 0.45;
        const refTauCA = 0.35;
        const decayT = Math.exp(-this.Ts / refTauT);
        const decayCA = Math.exp(-this.Ts / refTauCA);
        this.tRefFiltered = safeTGoal + (this.tRefFiltered - safeTGoal) * decayT;
        this.caRefFiltered = xStar[0] + (this.caRefFiltered - xStar[0]) * decayCA;

        const qCaW = this.wCA / (this.sCA * this.sCA);
        const qTW = this.wT / (this.sT * this.sT);
        const qSafetyT = 40.0 / (this.sT * this.sT);
        const rQW = this.moveWeight / (this.sQ * this.sQ);
        const rTcW = this.moveWeight / (this.sTc * this.sTc);
        const ruQW = 0.002 / (this.sQ * this.sQ);
        const ruTcW = 0.002 / (this.sTc * this.sTc);

        const Pterm = this.getTerminalDARE(xStar, uStar, qCaW, qTW, rQW, rTcW);

        const nearHighTempTransient = (xStar[1] > 352 && Math.abs(this.xHat[1] - xStar[1]) > 2.5) ||
                                      (this.xHat[0] > xStar[0] + 0.06 && Math.abs(this.xHat[1] - xStar[1]) > 3);
        const effHorizonSec = Math.max(this.horizonSec, nearHighTempTransient ? 0.85 : 0.4);
        const Np = Math.max(20, Math.min(60, Math.round(effHorizonSec / this.Ts)));
        const blocks = this.buildBlocks(Np);
        const Nc = blocks.length;
        const nVars = 2 * Nc;

        const stepToBlock = new Int32Array(Np);
        for (let b = 0; b < Nc; b++) {
            for (let k = blocks[b].start; k < blocks[b].end; k++) stepToBlock[k] = b;
        }

        const xGoalTerminal = [xStar[0], safeTGoal];
        const xRef = new Array(Np + 1);
        let tr = this.tRefFiltered, cr = this.caRefFiltered;
        xRef[0] = [cr, tr];
        for (let k = 1; k <= Np; k++) {
            cr = xStar[0] + (cr - xStar[0]) * decayCA;
            tr = safeTGoal + (tr - safeTGoal) * decayT;
            xRef[k] = [cr, tr];
        }

        const uNomQ = new Float64Array(Np);
        const uNomTc = new Float64Array(Np);
        if (this.lastUSeq && this.lastUSeq.length >= 4) {
            const oldNp = this.lastUSeq.length >> 1;
            for (let k = 0; k < Np; k++) {
                const src = Math.min(oldNp - 1, k + 1);
                uNomQ[k] = this.lastUSeq[2 * src];
                uNomTc[k] = this.lastUSeq[2 * src + 1];
            }
        } else {
            for (let k = 0; k < Np; k++) {
                uNomQ[k] = uStar[0];
                uNomTc[k] = uStar[1];
            }
        }

        const tRunawayCeil = Math.max(safeTGoal, xStar[1], this.xHat[1]) + 2.0;

        const evalTrajCost = (uQ, uTc) => {
            const xs = new Array(Np + 1);
            xs[0] = [this.xHat[0], this.xHat[1]];
            let maxT = xs[0][1];
            let cost = 0;
            for (let k = 0; k < Np; k++) {
                xs[k + 1] = this.stepModel(xs[k][0], xs[k][1], uQ[k], uTc[k]);
                if (xs[k + 1][1] > maxT) maxT = xs[k + 1][1];
                const isLast = (k === Np - 1);
                const ref = isLast ? xGoalTerminal : xRef[k + 1];
                const eCA = xs[k + 1][0] - ref[0];
                const eT = xs[k + 1][1] - ref[1];
                const tEx = Math.max(0, xs[k + 1][1] - tRunawayCeil);
                if (!isLast) {
                    cost += 0.5 * (qCaW * eCA * eCA + qTW * eT * eT + qSafetyT * tEx * tEx);
                } else {
                    const p00 = Pterm[0][0], p01 = Pterm[0][1], p11 = Pterm[1][1];
                    cost += 0.5 * (p00 * eCA * eCA + 2 * p01 * eCA * eT + p11 * eT * eT + qSafetyT * tEx * tEx);
                }
            }
            for (let b = 0; b < Nc; b++) {
                const len = blocks[b].end - blocks[b].start;
                const k0 = blocks[b].start;
                const pQ = b === 0 ? this.uPrev[0] : uQ[blocks[b - 1].start];
                const pTc = b === 0 ? this.uPrev[1] : uTc[blocks[b - 1].start];
                const dQ = uQ[k0] - pQ, dTc = uTc[k0] - pTc;
                cost += 0.5 * (rQW * dQ * dQ + rTcW * dTc * dTc + len * (ruQW * (uQ[k0] - uStar[0]) ** 2 + ruTcW * (uTc[k0] - uStar[1]) ** 2));
            }
            return { xs, maxT, cost };
        };

        let roll = evalTrajCost(uNomQ, uNomTc);
        if (roll.maxT > Math.max(this.xHat[1], Tsp) + 25 || roll.maxT > 405) {
            const altQ = new Float64Array(Np).fill(this.xHat[0] > xStar[0] + 0.05 ? this.qMax : uStar[0]);
            const altTc = new Float64Array(Np).fill(this.tcMin);
            const altRoll = evalTrajCost(altQ, altTc);
            if (altRoll.maxT < roll.maxT) {
                for (let k = 0; k < Np; k++) { uNomQ[k] = altQ[k]; uNomTc[k] = altTc[k]; }
                roll = altRoll;
            }
        }

        const lb = new Float64Array(nVars);
        const ub = new Float64Array(nVars);
        const isTransient = (Math.abs(this.xHat[1] - Tsp) > 1.0 || Math.abs(this.xHat[0] - CAsp) > 0.02);
        const sqpIters = isTransient ? 2 : 1;

        for (let sqp = 0; sqp < sqpIters; sqp++) {
            const xs = roll.xs;
            const uBlkQ = new Float64Array(Nc);
            const uBlkTc = new Float64Array(Nc);
            for (let b = 0; b < Nc; b++) {
                const len = blocks[b].end - blocks[b].start;
                let sq = 0, st = 0;
                for (let k = blocks[b].start; k < blocks[b].end; k++) {
                    sq += uNomQ[k]; st += uNomTc[k];
                }
                uBlkQ[b] = sq / len;
                uBlkTc[b] = st / len;
                lb[2 * b] = this.qMin - uBlkQ[b];
                ub[2 * b] = this.qMax - uBlkQ[b];
                lb[2 * b + 1] = this.tcMin - uBlkTc[b];
                ub[2 * b + 1] = this.tcMax - uBlkTc[b];
            }

            const S0 = new Array(Np), S1 = new Array(Np);
            let prev0 = new Float64Array(nVars), prev1 = new Float64Array(nVars);

            for (let k = 0; k < Np; k++) {
                const { Ad, Bd } = this.linearizeStep(xs[k][0], xs[k][1], uNomQ[k], uNomTc[k]);
                const cur0 = new Float64Array(nVars), cur1 = new Float64Array(nVars);
                const a00 = Ad[0][0], a01 = Ad[0][1], a10 = Ad[1][0], a11 = Ad[1][1];
                for (let c = 0; c < nVars; c++) {
                    cur0[c] = a00 * prev0[c] + a01 * prev1[c];
                    cur1[c] = a10 * prev0[c] + a11 * prev1[c];
                }
                const bi = 2 * stepToBlock[k];
                cur0[bi] += Bd[0][0]; cur0[bi + 1] += Bd[0][1];
                cur1[bi] += Bd[1][0]; cur1[bi + 1] += Bd[1][1];
                S0[k] = cur0; S1[k] = cur1;
                prev0 = cur0; prev1 = cur1;
            }

            const H = Array.from({ length: nVars }, () => new Float64Array(nVars));
            const g = new Float64Array(nVars);

            for (let k = 0; k < Np; k++) {
                const isLast = (k === Np - 1);
                const r0 = S0[k], r1 = S1[k];
                const ref = isLast ? xGoalTerminal : xRef[k + 1];
                const eCA = xs[k + 1][0] - ref[0];
                const eT = xs[k + 1][1] - ref[1];
                const tEx = Math.max(0, xs[k + 1][1] - tRunawayCeil);
                const wTHinge = tEx > 0 ? qSafetyT : 0;

                if (!isLast) {
                    const g0 = qCaW * eCA;
                    const g1 = qTW * eT + wTHinge * tEx;
                    for (let i = 0; i < nVars; i++) {
                        const s0i = r0[i], s1i = r1[i];
                        if (s0i === 0 && s1i === 0) continue;
                        g[i] += g0 * s0i + g1 * s1i;
                        const w0i = qCaW * s0i;
                        const w1i = (qTW + wTHinge) * s1i;
                        const Hi = H[i];
                        for (let j = i; j < nVars; j++) Hi[j] += w0i * r0[j] + w1i * r1[j];
                    }
                } else {
                    const p00 = Pterm[0][0], p01 = Pterm[0][1], p11 = Pterm[1][1];
                    const g0 = p00 * eCA + p01 * eT;
                    const g1 = p01 * eCA + p11 * eT + wTHinge * tEx;
                    for (let i = 0; i < nVars; i++) {
                        const s0i = r0[i], s1i = r1[i];
                        if (s0i === 0 && s1i === 0) continue;
                        g[i] += g0 * s0i + g1 * s1i;
                        const w0i = p00 * s0i + p01 * s1i;
                        const w1i = p01 * s0i + (p11 + wTHinge) * s1i;
                        const Hi = H[i];
                        for (let j = i; j < nVars; j++) Hi[j] += w0i * r0[j] + w1i * r1[j];
                    }
                }
            }

            for (let b = 0; b < Nc; b++) {
                const len = blocks[b].end - blocks[b].start;
                const iQ = 2 * b, iTc = 2 * b + 1;
                const prevQ = b === 0 ? this.uPrev[0] : uBlkQ[b - 1];
                const prevTc = b === 0 ? this.uPrev[1] : uBlkTc[b - 1];
                const dQ = uBlkQ[b] - prevQ, dTc = uBlkTc[b] - prevTc;
                g[iQ] += rQW * dQ + ruQW * len * (uBlkQ[b] - uStar[0]);
                g[iTc] += rTcW * dTc + ruTcW * len * (uBlkTc[b] - uStar[1]);
                H[iQ][iQ] += rQW + ruQW * len;
                H[iTc][iTc] += rTcW + ruTcW * len;

                if (b > 0) {
                    const pQ = 2 * (b - 1), pTc = 2 * (b - 1) + 1;
                    g[pQ] -= rQW * dQ;
                    g[pTc] -= rTcW * dTc;
                    H[pQ][pQ] += rQW; H[pTc][pTc] += rTcW;
                    H[pQ][iQ] -= rQW; H[pTc][iTc] -= rTcW;
                }
            }

            for (let i = 0; i < nVars; i++) {
                H[i][i] += 1e-8;
                for (let j = i + 1; j < nVars; j++) H[j][i] = H[i][j];
            }

            const dz = this.solveBoxQP(H, g, lb, ub);

            const candQ = new Float64Array(Np), candTc = new Float64Array(Np);
            const steps = isTransient ? [1.0, 0.5, 0.25, 0.1] : [1.0];
            let accepted = false;
            for (const step of steps) {
                for (let b = 0; b < Nc; b++) {
                    const uqNew = Math.max(this.qMin, Math.min(this.qMax, uBlkQ[b] + step * dz[2 * b]));
                    const utcNew = Math.max(this.tcMin, Math.min(this.tcMax, uBlkTc[b] + step * dz[2 * b + 1]));
                    for (let k = blocks[b].start; k < blocks[b].end; k++) {
                        candQ[k] = uqNew; candTc[k] = utcNew;
                    }
                }
                if (!isTransient) {
                    for (let k = 0; k < Np; k++) { uNomQ[k] = candQ[k]; uNomTc[k] = candTc[k]; }
                    accepted = true;
                    break;
                }
                const candRoll = evalTrajCost(candQ, candTc);
                if (candRoll.cost <= roll.cost * 1.02 || candRoll.maxT <= tRunawayCeil) {
                    for (let k = 0; k < Np; k++) { uNomQ[k] = candQ[k]; uNomTc[k] = candTc[k]; }
                    roll = candRoll;
                    accepted = true;
                    break;
                }
            }
            if (!accepted && sqp === 0) {
                for (let b = 0; b < Nc; b++) {
                    const uqNew = Math.max(this.qMin, Math.min(this.qMax, uBlkQ[b] + 0.05 * dz[2 * b]));
                    const utcNew = Math.max(this.tcMin, Math.min(this.tcMax, uBlkTc[b] + 0.05 * dz[2 * b + 1]));
                    for (let k = blocks[b].start; k < blocks[b].end; k++) { uNomQ[k] = uqNew; uNomTc[k] = utcNew; }
                }
                roll = evalTrajCost(uNomQ, uNomTc);
            }
        }

        this.lastUSeq = new Float64Array(2 * Np);
        for (let k = 0; k < Np; k++) {
            this.lastUSeq[2 * k] = uNomQ[k];
            this.lastUSeq[2 * k + 1] = uNomTc[k];
        }

        const qCmd = Math.max(this.qMin, Math.min(this.qMax, uNomQ[0]));
        const tcCmd = Math.max(this.tcMin, Math.min(this.tcMax, uNomTc[0]));
        this.uPrev = [qCmd, tcCmd];
        return { q: qCmd, Tc: tcCmd, target, xHat: this.xHat.slice(), dStep: this.dStep.slice() };
    }
}

if (typeof module !== 'undefined' && module.exports) {
    module.exports = CSTRMPC;
}
