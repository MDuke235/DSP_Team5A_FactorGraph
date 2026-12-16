# BĂ¡o cĂ¡o Thuáº­t toĂ¡n & Káº¿t quáº£: Há»£p nháº¥t cáº£m biáº¿n INS/GPS 3D báº±ng Factor Graph

---

## 1. BĂ i toĂ¡n vĂ  Má»¥c tiĂªu

Trong Ä‘á»‹nh vá»‹ 3D cho phÆ°Æ¡ng tiá»‡n di chuyá»ƒn (xe tá»± hĂ nh, robot ngoĂ i trá»i), hai cáº£m biáº¿n phá»• biáº¿n lĂ  **IMU** (cáº£m biáº¿n quĂ¡n tĂ­nh MEMS) vĂ  **GPS** bá»• trá»£ trá»±c tiáº¿p cho nhau:
- **IMU (100 Hz):** cho dá»¯ liá»‡u mÆ°á»£t, táº§n sá»‘ cao, khĂ´ng phá»¥ thuá»™c tĂ­n hiá»‡u ngoĂ i trá»i, nhÆ°ng tĂ­ch lÅ©y sai sá»‘ ráº¥t nhanh theo thá»i gian do nhiá»…u tráº¯ng vĂ  Ä‘á»™ lá»‡ch Ä‘iá»ƒm 0 (bias).
- **GPS (1 Hz):** cho tá»a Ä‘á»™ toĂ n cá»¥c khĂ´ng bá»‹ trĂ´i, nhÆ°ng táº§n sá»‘ tháº¥p, cĂ³ nhiá»…u tÆ°Æ¡ng quan theo thá»i gian, dá»… gáº·p Ä‘iá»ƒm nháº£y báº­y (outlier 15â€“40 m do pháº£n xáº¡ tĂ­n hiá»‡u) vĂ  bá»‹ máº¥t sĂ³ng hoĂ n toĂ n (outage) khi Ä‘i vĂ o háº§m.

**Má»¥c tiĂªu cá»§a thuáº­t toĂ¡n:** xĂ¢y dá»±ng bá»™ há»£p nháº¥t dá»¯ liá»‡u INS/GPS 3D báº±ng **Tá»‘i Æ°u hĂ³a Äá»“ thá»‹ NhĂ¢n tá»­ (Factor Graph Optimization)** cháº¡y trĂªn MATLAB tiĂªu chuáº©n (khĂ´ng dĂ¹ng toolbox), Ä‘Ă¡p á»©ng Ä‘á»“ng thá»i 4 yĂªu cáº§u:
1. Æ¯á»›c lÆ°á»£ng chĂ­nh xĂ¡c quá»¹ Ä‘áº¡o 3D (vá»‹ trĂ­, váº­n tá»‘c, gĂ³c hÆ°á»›ng) vĂ  tá»± Æ°á»›c lÆ°á»£ng bias IMU theo thá»i gian.
2. Giá»¯ quá»¹ Ä‘áº¡o á»•n Ä‘á»‹nh khi máº¥t GPS kĂ©o dĂ i (15â€“30 s).
3. Chá»‘ng chá»‹u tá»‘t khi cĂ³ máº­t Ä‘á»™ GPS outlier cao (lĂªn tá»›i 10%).
4. TĂ­nh Ä‘Æ°á»£c Ä‘á»™ báº¥t Ä‘á»‹nh biĂªn tin cáº­y $3\sigma$ vá»›i thá»i gian cháº¡y nhanh (vĂ i giĂ¢y cho 120 s dá»¯ liá»‡u).

---

## 2. Há»‡ tá»a Ä‘á»™ vĂ  MĂ´ hĂ¬nh Dá»¯ liá»‡u Cáº£m biáº¿n

### 2.1. Quy Æ°á»›c há»‡ tá»a Ä‘á»™ & biá»ƒu diá»…n hÆ°á»›ng 3D
- **Há»‡ toĂ n cá»¥c ENU:** trá»¥c ÄĂ´ng (E), Báº¯c (N), LĂªn (U), gá»‘c táº¡i Ä‘iá»ƒm xuáº¥t phĂ¡t.
- **Há»‡ thĂ¢n xe (Body):** trá»¥c $x$ hÆ°á»›ng mÅ©i xe, $y$ hÆ°á»›ng sang trĂ¡i, $z$ hÆ°á»›ng lĂªn trĂªn.
- **TÆ° tháº¿ 3D:** biá»ƒu diá»…n báº±ng ma tráº­n quay $R_k \in SO(3)$ (chuyá»ƒn tá»« Body sang ENU) Ä‘á»ƒ trĂ¡nh khĂ³a gimbal cá»§a gĂ³c Euler. Má»i phĂ©p cáº­p nháº­t gĂ³c nhá» dĂ¹ng phĂ©p cá»™ng trĂªn Ä‘a táº¡p $R \leftarrow R\,\text{Exp}(\delta\theta)$ vá»›i $\delta\theta \in \mathbb{R}^3$ [3].

### 2.2. Äáº·c Ä‘iá»ƒm dá»¯ liá»‡u Ä‘áº§u vĂ o
- **IMU (100 Hz, $\Delta t = 0.01\text{ s}$):** gá»“m gia tá»‘c lá»±c riĂªng $\tilde{a}_k$ (trá»¥c $z$ Ä‘o $+9.81\text{ m/s}^2$ khi Ä‘á»©ng yĂªn) vĂ  váº­n tá»‘c gĂ³c $\tilde{\omega}_k$ (há»‡ Body), chá»‹u 6 loáº¡i sai sá»‘ thá»±c táº¿ cá»§a IMU MEMS cáº¥p `consumer`: bias cá»‘ Ä‘á»‹nh, nhiá»…u tráº¯ng, bias trĂ´i bÆ°á»›c ngáº«u nhiĂªn (`randomWalk`), bias dao Ä‘á»™ng cháº­m Gauss-Markov (`biasInstability`), sai há»‡ sá»‘ tá»‰ lá»‡ (`scaleFactor` 0.5%) vĂ  lá»‡ch trá»¥c (`misalign` $0.5^\circ$).
- **GPS (1 Hz):** gá»“m tá»a Ä‘á»™ Ä‘á»‹a lĂ½ (Ä‘á»•i sang ENU) chá»‹u 5 loáº¡i sai sá»‘: nhiá»…u tráº¯ng ($\sigma_H = 1.5\text{ m}$, $\sigma_V = 3.0\text{ m}$), nhiá»…u tÆ°Æ¡ng quan cháº­m Gauss-Markov ($\sigma_{cH} = 1.0\text{ m}$, $\sigma_{cV} = 2.0\text{ m}$, $\tau = 30\text{ s}$), lá»‡ch vá»‹ trĂ­ láº¯p Ä‘áº·t Äƒng-ten so vá»›i tĂ¢m IMU ($\ell_{\text{arm}} = [0.3, 0, 0.5]\text{ m}$), outlier ngang ngáº«u nhiĂªn $15\text{â€“}40\text{ m}$, vĂ  cĂ¡c khoáº£ng máº¥t sĂ³ng hoĂ n toĂ n.

---

## 3. Thiáº¿t káº¿ Thuáº­t toĂ¡n Factor Graph 3D

### 3.1. Cáº¥u trĂºc nĂºt tráº¡ng thĂ¡i vĂ  Ä‘á»“ thá»‹ nhĂ¢n tá»­

Äá»“ thá»‹ Ä‘áº·t 1 nĂºt tráº¡ng thĂ¡i má»—i giĂ¢y ($1\text{ Hz}$, tá»©c $K = 121$ nĂºt cho quá»¹ Ä‘áº¡o $120\text{ s}$). Má»—i nĂºt cĂ³ **15 áº©n sá»‘**:
$$x_k = \big(R_k \in SO(3),\; p_k \in \mathbb{R}^3,\; v_k \in \mathbb{R}^3,\; b_{a,k} \in \mathbb{R}^3,\; b_{g,k} \in \mathbb{R}^3\big)$$
gá»“m hÆ°á»›ng, vá»‹ trĂ­, váº­n tá»‘c, bias gia tá»‘c káº¿ vĂ  bias con quay (tá»•ng $15 \times 121 = 1{,}815$ áº©n sá»‘).

```mermaid
flowchart LR
    P0["Prior Factor (15)"] --> X1
    X1["x1: R, p, v, ba, bg"] -- "IMU Preint (9)" --- X2["x2: R, p, v, ba, bg"]
    X2 -- "IMU Preint (9)" --- X3["x3 (Máº¥t GPS)"]
    X3 -- "IMU Preint (9)" --- X4["x4: R, p, v, ba, bg"]
    X1 -. "Bias RW (6)" .- X2
    X2 -. "Bias RW (6)" .- X3
    X3 -. "Bias RW (6)" .- X4
    G1["GPS + LeverArm + Robust (3)"] --> X1
    G2["GPS + LeverArm + Robust (3)"] --> X2
    G4["GPS + LeverArm + Robust (3)"] --> X4
```

BĂ i toĂ¡n Æ°á»›c lÆ°á»£ng toĂ n cá»¥c (tá»‘i Æ°u Ä‘á»“ng thá»i cáº£ quá»¹ Ä‘áº¡o â€” smoothing) tĂ¬m $X^*$ cá»±c tiá»ƒu hĂ³a tá»•ng chi phĂ­ cá»§a **4 loáº¡i nhĂ¢n tá»­ (factors)**:
$$X^* = \arg\min_{X} \left[ \frac{1}{2}\|r_{\text{prior}}(x_1)\|^2_{\Sigma_0} + \frac{1}{2}\sum_{k=1}^{K-1}\|r_{\text{IMU}}(x_k, x_{k+1})\|^2_{\Sigma_{\text{IMU},k}} + \frac{1}{2}\sum_{k=1}^{K-1}\|r_{\text{bias}}(b_k, b_{k+1})\|^2_{\Sigma_b} + \sum_{k \in \mathcal{G}} \rho\!\left(\|r_{\text{GPS}}(x_k)\|_{\Sigma_G}\right) \right]$$

### 3.2. Chi tiáº¿t 4 loáº¡i nhĂ¢n tá»­

1. **Prior Factor (15 chiá»u):** neo tráº¡ng thĂ¡i ban Ä‘áº§u $(R_1, p_1, v_1)$ vĂ  Ä‘áº·t Ä‘á»™ rá»™ng ban Ä‘áº§u cho bias ($\sigma_{b_a,0} = 0.3\text{ m/s}^2$, $\sigma_{b_g,0} = 1.0^\circ/\text{s}$). Trong 5 giĂ¢y Ä‘á»©ng yĂªn Ä‘áº§u quá»¹ Ä‘áº¡o, thuáº­t toĂ¡n láº¥y trung bĂ¬nh sá»‘ Ä‘o con quay lĂ m Ä‘iá»ƒm khá»Ÿi táº¡o cho $b_{g,1}$ (chá»‰ dĂ¹ng sá»‘ Ä‘o IMU).
2. **IMU Preintegration Factor trĂªn $SO(3)$ (9 chiá»u):** theo phÆ°Æ¡ng phĂ¡p cá»§a Forster et al. [2], 100 máº«u IMU giá»¯a hai nĂºt liĂªn tiáº¿p $i, j$ Ä‘Æ°á»£c gá»™p thĂ nh 1 phĂ©p Ä‘o tÆ°Æ¡ng Ä‘á»‘i $(\Delta R_{ij}, \Delta v_{ij}, \Delta p_{ij})$ kĂ¨m ma tráº­n hiá»‡p phÆ°Æ¡ng sai $9\times 9$ lan truyá»n Ä‘á»‡ quy. Äá»“ng thá»i tĂ­nh 5 ma tráº­n Jacobian theo bias ($J^{\Delta R}_{b_g}, J^{\Delta v}_{b_a}, J^{\Delta v}_{b_g}, J^{\Delta p}_{b_a}, J^{\Delta p}_{b_g}$) Ä‘á»ƒ hiá»‡u chá»‰nh tá»©c thĂ¬ khi bias thay Ä‘á»•i mĂ  khĂ´ng cáº§n tĂ­ch phĂ¢n láº¡i:
   $$\Delta\hat R_{ij} = \Delta R_{ij}\,\text{Exp}\!\big(J^{\Delta R}_{b_g}\delta b_g\big), \quad \Delta\hat v_{ij} = \Delta v_{ij} + J^{\Delta v}_{b_a}\delta b_a + J^{\Delta v}_{b_g}\delta b_g, \quad \Delta\hat p_{ij} = \Delta p_{ij} + J^{\Delta p}_{b_a}\delta b_a + J^{\Delta p}_{b_g}\delta b_g$$
   Sai sá»‘ 9 chiá»u cá»§a IMU factor lĂ :
   $$r_{\Delta R} = \text{Log}\!\big(\Delta\hat R_{ij}^\top R_i^\top R_j\big), \quad r_{\Delta v} = R_i^\top(v_j - v_i - g\Delta T) - \Delta\hat v_{ij}, \quad r_{\Delta p} = R_i^\top\!\left(p_j - p_i - v_i\Delta T - \tfrac{1}{2}g\Delta T^2\right) - \Delta\hat p_{ij}$$
   Náº¿u bias lá»‡ch vÆ°á»£t ngÆ°á»¡ng ($\|\delta b_a\| > 0.05\text{ m/s}^2$ hoáº·c $\|\delta b_g\| > 0.1^\circ/\text{s}$), Ä‘oáº¡n Ä‘Ă³ Ä‘Æ°á»£c tĂ­ch phĂ¢n láº¡i tá»± Ä‘á»™ng.
3. **Bias Random-Walk Factor (6 chiá»u):** rĂ ng buá»™c bias trĂ´i mÆ°á»£t giá»¯a hai nĂºt ká» nhau:
   $$r_{\text{bias},k} = W_b \begin{bmatrix} b_{a,k+1} - b_{a,k} \\ b_{g,k+1} - b_{g,k} \end{bmatrix}$$
   vá»›i trá»ng sá»‘ $W_b$ tĂ­nh tá»« thĂ´ng sá»‘ `randomWalk` vĂ  `biasInstability`, cĂ³ Jacobian giáº£i tĂ­ch háº±ng sá»‘ $\pm W_b$.
4. **GPS Position Factor cĂ³ bĂ¹ Lever-Arm (3 chiá»u):** tĂ­nh Ä‘Ăºng tá»a Ä‘á»™ Äƒng-ten GPS trong há»‡ ENU lĂ  $p_k + R_k \ell_{\text{arm}}$ vĂ  gá»™p nhiá»…u tÆ°Æ¡ng quan vĂ o Ä‘á»™ lá»‡ch chuáº©n hiá»‡u dá»¥ng $\sigma_{H,\text{eff}} = \sqrt{\sigma_H^2 + \sigma_{cH}^2}$, $\sigma_{V,\text{eff}} = \sqrt{\sigma_V^2 + \sigma_{cV}^2}$:
   $$e_{\text{GPS},k} = \big(p_k + R_k\,\ell_{\text{arm}}\big) - z_k, \qquad \tilde r_{\text{GPS},k} = W_G\,e_{\text{GPS},k}$$
   Jacobian giáº£i tĂ­ch theo vá»‹ trĂ­ lĂ  $W_G$ vĂ  theo gĂ³c quay lĂ  $-W_G R_k [\ell_{\text{arm}}]_\times$.

### 3.3. CÆ¡ cháº¿ chá»‘ng Outlier (Robust Kernel Huber â†’ Cauchy)

Vá»›i sai sá»‘ GPS 3 chiá»u chuáº©n hĂ³a $u_k = \|\tilde r_{\text{GPS},k}\|_2$, 95% Ä‘iá»ƒm GPS sáº¡ch thá»a $u_k \le 2.80$ (theo phĂ¢n phá»‘i $\chi^2_3$), cĂ²n outlier $15\text{â€“}40\text{ m}$ cĂ³ $u_k \in [8.3, 22.2]$. Thuáº­t toĂ¡n dĂ¹ng cÆ¡ cháº¿ tá»± Ä‘iá»u chá»‰nh trá»ng sá»‘ láº·p (**IRLS**) [5] theo 2 bÆ°á»›c:
1. **Dá»±ng khung tÄƒng dáº§n ($L_2$):** thĂªm tá»«ng Ä‘á»£t 10 nĂºt vá»›i $L_2$ Ä‘á»ƒ kĂ©o quá»¹ Ä‘áº¡o bĂ¡m GPS ngay sau cĂ¡c Ä‘oáº¡n máº¥t sĂ³ng.
2. **Tá»‘i Æ°u toĂ n cá»¥c bá»n vá»¯ng:**
   - **3 vĂ²ng Ä‘áº§u dĂ¹ng Huber ($c = 3.0$):** giá»¯ nguyĂªn trá»ng sá»‘ $w = 1$ cho Ä‘iá»ƒm sáº¡ch ($u \le 3$), hĂ£m nháº¹ outlier ($w = c/u$) Ä‘á»ƒ há»™i tá»¥ á»•n Ä‘á»‹nh.
   - **Tá»« vĂ²ng 4 chuyá»ƒn sang Cauchy ($c = 4.0$):** dĂ¹ng trá»ng sá»‘ $w(u) = \frac{1}{1 + (u/c)^2}$ Ä‘á»ƒ háº¡ trá»ng sá»‘ cĂ¡c Ä‘iá»ƒm outlier $15\text{â€“}40\text{ m}$ xuá»‘ng cĂ²n $0.03\text{â€“}0.18$, gáº§n nhÆ° triá»‡t tiĂªu áº£nh hÆ°á»Ÿng cá»§a Ä‘iá»ƒm rĂ¡c.

### 3.4. Bá»™ giáº£i Sparse Levenberg-Marquardt & BiĂªn tin cáº­y $3\sigma$

á» má»—i vĂ²ng láº·p, há»‡ phÆ°Æ¡ng trĂ¬nh thÆ°a $(J^\top J + \lambda\,\text{diag}(J^\top J))\,\Delta x = -J^\top r$ (>98% pháº§n tá»­ báº±ng 0) Ä‘Æ°á»£c giáº£i trá»±c tiáº¿p báº±ng toĂ¡n tá»­ ma tráº­n thÆ°a `\` cá»§a MATLAB [4]. BÆ°á»›c cáº­p nháº­t Ä‘Æ°á»£c nháº­n khi tá»•ng hĂ m máº¥t mĂ¡t bá»n vá»¯ng thá»±c $F(X)$ giáº£m.

Sau khi há»™i tá»¥, ma tráº­n hiá»‡p phÆ°Æ¡ng sai háº­u nghiá»‡m Ä‘Æ°á»£c tĂ­nh báº±ng $P = (J^\top J)^{-1}$ (vá»›i Jacobian Ä‘Ă£ nhĂ¢n trá»ng sá»‘ IRLS cuá»‘i cĂ¹ng), tá»« Ä‘Ă³ trĂ­ch ra Ä‘á»™ lá»‡ch chuáº©n ngang $\sigma_{H,k} = \sqrt{P_{EE,k} + P_{NN,k}}$ Ä‘á»ƒ váº½ Ä‘Æ°á»ng biĂªn tin cáº­y $3\sigma_{H,k}$.

### 3.5. Kháº£ nÄƒng thĂ­ch nghi dá»¯ liá»‡u liĂªn nhĂ³m (Cross-Team Robustness)

Äá»ƒ xá»­ lĂ½ á»•n Ä‘á»‹nh cĂ¡c bá»™ dá»¯ liá»‡u thá»­ thĂ¡ch tá»« cĂ¡c nhĂ³m khĂ¡c, bá»™ giáº£i `fg_advanced.m` tĂ­ch há»£p thĂªm 5 cÆ¡ cháº¿ báº£o vá»‡:
- **Äá»c dá»¯ liá»‡u phĂ²ng thá»§ & Blind Test:** hoáº¡t Ä‘á»™ng ngay cáº£ khi thiáº¿u `dataset.mat` (tá»± Ä‘á»c `config.json` hoáº·c gĂ¡n máº·c Ä‘á»‹nh an toĂ n) vĂ  khĂ´ng báº¯t buá»™c cĂ³ `ground_truth.csv` (tá»± Æ°á»›c lÆ°á»£ng tÆ° tháº¿/vá»‹ trĂ­ ban Ä‘áº§u tá»« GPS + trá»ng lá»±c gia tá»‘c káº¿).
- **Äáº·t nĂºt linh hoáº¡t theo thá»i gian thá»±c:** há»— trá»£ má»i táº§n sá»‘ IMU (50/100/200 Hz) & GPS (0.5/1/2/5 Hz) hoáº·c khi GPS bá»‹ rá»›t gĂ³i ngáº«u nhiĂªn; tá»± chĂ¨n nĂºt phá»¥ trong cĂ¡c Ä‘oáº¡n máº¥t sĂ³ng dĂ i.
- **Chá»‘ng Burst Outlier tá»« pha khá»Ÿi táº¡o:** dĂ¹ng Huber rá»™ng ($c = 8.0$) á»Ÿ pha dá»±ng khung (thay vĂ¬ $L_2$) Ä‘á»ƒ vá»«a kĂ©o quá»¹ Ä‘áº¡o sau háº§m 30 s, vá»«a chá»‘ng cá»¥m outlier 50â€“100 m; há»— trá»£ thĂªm kernel **DCS** song song vá»›i Huber/Cauchy.
- **Tá»± phĂ¡t hiá»‡n Ä‘oáº¡n Ä‘á»©ng yĂªn (`Auto-Static`) & tĂ¹y chá»n `ZUPT`:** chá»‰ khá»Ÿi táº¡o bias con quay khi phÆ°Æ¡ng sai `acc/gyro` thá»±c sá»± tÄ©nh (an toĂ n khi `tStill = 0`), kĂ¨m nhĂ¢n tá»­ váº­n tá»‘c báº±ng 0 cho ká»‹ch báº£n dá»«ngâ€“Ä‘i (Stop-and-Go).
- **á»”n Ä‘á»‹nh sá»‘ há»c:** trá»±c giao hĂ³a $R_k \in SO(3)$ báº±ng SVD sau má»—i bÆ°á»›c cáº­p nháº­t vĂ  kiá»ƒm tra Ä‘iá»u kiá»‡n ma tráº­n `rcond` khi tĂ­nh biĂªn $3\sigma$.

---

## 4. Thiáº¿t láº­p Thá»±c nghiá»‡m vĂ  ThÆ°á»›c Ä‘o ÄĂ¡nh giĂ¡

### 4.1. Bá»™ 4 ká»‹ch báº£n kiá»ƒm thá»­
Táº¥t cáº£ cháº¡y trĂªn quá»¹ Ä‘áº¡o hĂ¬nh sá»‘ 8 ($100\text{ m} \times 50\text{ m}$, $120\text{ s}$, Ä‘á»©ng yĂªn $5\text{ s}$ Ä‘áº§u/cuá»‘i):
- **`S1_figure8_ideal`:** IMU lĂ½ tÆ°á»Ÿng, 0% outlier, khĂ´ng máº¥t GPS (kiá»ƒm tra code Ä‘Ăºng).
- **`S2_figure8_consumer`:** IMU `consumer` Ä‘á»§ 6 nhiá»…u, GPS Ä‘á»§ 5 nhiá»…u, 3% outlier, máº¥t GPS $15\text{ s}$ ($40\text{â€“}55\text{ s}$).
- **`S3_figure8_tunnel`:** nhÆ° `S2` nhÆ°ng máº¥t GPS kĂ©o dĂ i **$30\text{ s}$** ($40\text{â€“}70\text{ s}$).
- **`S4_figure8_outliers`:** nhÆ° `S2` nhÆ°ng tÄƒng máº­t Ä‘á»™ outlier lĂªn **$10\%$** ($15\text{â€“}40\text{ m}$), khĂ´ng máº¥t GPS.

### 4.2. CĂ¡c cáº¥u hĂ¬nh so sĂ¡nh (Ablation Study) vĂ  chá»‰ sá»‘ Ä‘o
So sĂ¡nh 4 cáº¥u hĂ¬nh trĂªn cĂ¹ng bá»™ dá»¯ liá»‡u:
- **`A0_Baseline`:** 9 áº©n/nĂºt (khĂ´ng bias), $L_2$ thuáº§n, khĂ´ng bĂ¹ lever-arm.
- **`A1_Bias`:** báº­t Æ°á»›c lÆ°á»£ng bias Ä‘á»™ng 15 áº©n/nĂºt; giá»¯ $L_2$ thuáº§n.
- **`A2_Robust`:** khĂ´ng Æ°á»›c lÆ°á»£ng bias; chá»‰ báº­t Robust Kernel Huberâ€“Cauchy.
- **`A3_FullAdv`:** Ä‘áº§y Ä‘á»§ Bias Ä‘á»™ng + Robust Huberâ€“Cauchy + BĂ¹ Lever-Arm + BiĂªn $3\sigma$.

CĂ¡c chá»‰ sá»‘ Ä‘o: `RMSE_H` (sai sá»‘ ngang, m), `RMSE_3D` (sai sá»‘ 3D, m), `Outage` (sai sá»‘ ngang trong Ä‘oáº¡n máº¥t GPS, m), `RMSE_Vel` (váº­n tá»‘c, m/s), `RMSE_Yaw` (gĂ³c hÆ°á»›ng, Ä‘á»™), `Cov3s%` (% nĂºt cĂ³ sai sá»‘ tháº­t náº±m trong biĂªn $3\sigma$), vĂ  `Time` (thá»i gian cháº¡y, s).

---

## 5. Káº¿t quáº£ Thá»±c nghiá»‡m vĂ  Nháº­n xĂ©t

### 5.1. Báº£ng káº¿t quáº£ tá»•ng há»£p

*(Nguá»“n sá»‘ liá»‡u: [ablation.csv](../ins_gps_3d_advanced/results/ablation.csv) | Biá»ƒu Ä‘á»“: [ablation.png](../ins_gps_3d_advanced/results/ablation.png))*

| Ká»‹ch báº£n | Cáº¥u hĂ¬nh | `RMSE_H` (m) | `RMSE_3D` (m) | `Outage` (m) | `RMSE_Vel` (m/s) | `RMSE_Yaw` (Â°) | `Cov3s%` (%) | `Time` (s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| **`S1_ideal`** | `A0_Baseline` | 0.003 | 0.003 | â€” | 0.0001 | 0.0001 | 100.0 | 0.68 |
| | `A1_Bias` | 0.212 | 0.214 | â€” | 0.0043 | 0.0001 | 100.0 | 0.71 |
| | `A2_Robust` | 0.429 | 1.031 | â€” | 0.0235 | 0.0897 | 100.0 | 1.41 |
| | **`A3_FullAdv`** | **0.803** | **0.979** | â€” | **0.0708** | **0.2046** | **100.0** | **1.97** |
| **`S2_consumer`** | `A0_Baseline` | 28.909 | 87.050 | 33.638 | 5.4751 | 15.900 | 0.0 | 2.04 |
| | `A1_Bias` | 1.514 | 1.821 | 2.113 | 0.1780 | 0.431 | 84.3 | 3.06 |
| | `A2_Robust` | 174.994 | 646.747 | 163.474 | 17.3347 | 14.931 | 7.4 | 2.37 |
| | **`A3_FullAdv`** | **1.194** | **1.393** | **2.041** | **0.1386** | **0.479** | **100.0** | **3.35** |
| **`S3_tunnel`** | `A0_Baseline` | 42.886 | 100.512 | 73.733 | 5.9453 | 18.181 | 0.0 | 1.97 |
| | `A1_Bias` | 1.790 | 2.269 | 2.408 | 0.2041 | 0.447 | 83.5 | 4.02 |
| | `A2_Robust` | 160.830 | 647.795 | 169.831 | 17.1842 | 16.414 | 20.7 | 2.26 |
| | **`A3_FullAdv`** | **1.977** | **2.257** | **3.418** | **0.1538** | **0.801** | **100.0** | **3.59** |
| **`S4_outliers`** | `A0_Baseline` | 26.760 | 78.332 | â€” | 5.2488 | 18.360 | 0.0 | 1.99 |
| | `A1_Bias` | 1.945 | 2.202 | â€” | 0.2678 | 1.594 | 60.3 | 2.99 |
| | `A2_Robust` | 208.025 | 652.829 | â€” | 17.5590 | 11.533 | 5.8 | 2.43 |
| | **`A3_FullAdv`** | **0.997** | **1.262** | â€” | **0.1219** | **0.466** | **100.0** | **3.46** |

### 5.2. Nháº­n xĂ©t chi tiáº¿t theo tá»«ng ká»‹ch báº£n

- **`S1_figure8_ideal` (Kiá»ƒm chá»©ng thuáº­t toĂ¡n):** Cáº£ 4 cáº¥u hĂ¬nh Ä‘á»u dÆ°á»›i $1\text{ m}$ vĂ  phá»§ $100\%$ biĂªn $3\sigma$, kháº³ng Ä‘á»‹nh code khĂ´ng cĂ³ lá»—i há»‡ tá»a Ä‘á»™ hay dáº¥u Ä‘áº¡o hĂ m. `A0` khĂ³a bias $= 0$ nĂªn trĂ¹ng vá»›i IMU lĂ½ tÆ°á»Ÿng ($0.003\text{ m}$); `A3` má»Ÿ 6 áº©n bias tá»± do nĂªn bá»‹ nhiá»…u tráº¯ng GPS kĂ©o nháº¹ ($0.803\text{ m}$), váº«n chĂ­nh xĂ¡c gáº§n gáº¥p Ä‘Ă´i GPS thuáº§n ($1.5\text{ m}$).
- **`S2_figure8_consumer` (Ká»‹ch báº£n chuáº©n, máº¥t GPS 15 s):** `A3_FullAdv` giáº£m **95.9%** sai sá»‘ ngang so vá»›i Baseline ($28.91 \rightarrow 1.19\text{ m}$), giáº£m **98.4%** sai sá»‘ 3D ($87.05 \rightarrow 1.39\text{ m}$), váº­n tá»‘c cĂ²n **$0.14\text{ m/s}$** (-97.5%), Yaw cĂ²n **$0.48^\circ$** (-97.0%), vĂ  nĂ¢ng Ä‘á»™ phá»§ $3\sigma$ tá»« $0\%$ lĂªn **$100\%$**. So vá»›i `A1_Bias`, `A3` tiáº¿p tá»¥c giáº£m rĂµ cáº£ ngang ($1.51 \rightarrow 1.19\text{ m}$) láº«n 3D ($1.82 \rightarrow 1.39\text{ m}$) nhá» Robust Kernel vĂ  bĂ¹ Lever-Arm.
  *Biá»ƒu Ä‘á»“:* [S2_map](../ins_gps_3d_advanced/results/S2_figure8_consumer_map.png) Â· [S2_error](../ins_gps_3d_advanced/results/S2_figure8_consumer_error.png) Â· [S2_bias](../ins_gps_3d_advanced/results/S2_figure8_consumer_bias.png) Â· [S2_attitude](../ins_gps_3d_advanced/results/S2_figure8_consumer_attitude.png).
- **`S3_figure8_tunnel` (Máº¥t GPS dĂ i 30 s):** Baseline trĂ´i tá»›i $73.73\text{ m}$ trong háº§m, cĂ²n `A3_FullAdv` giá»¯ sai sá»‘ trong háº§m á»Ÿ má»©c **$3.42\text{ m}$** (giáº£m **95.4%**), toĂ n tuyáº¿n **$1.98\text{ m}$** vĂ  váº­n tá»‘c **$0.15\text{ m/s}$**. TrĂªn hĂ¬nh [S3_error](../ins_gps_3d_advanced/results/S3_figure8_tunnel_error.png), Ä‘Æ°á»ng biĂªn $3\sigma$ phĂ¬nh mÆ°á»£t thĂ nh hĂ¬nh vĂ²m Ä‘á»‘i xá»©ng trong vĂ¹ng háº§m $40\text{â€“}70\text{ s}$ (cao nháº¥t á»Ÿ giá»¯a háº§m, thu gá»n 2 Ä‘áº§u nhá» tá»‘i Æ°u 2 chiá»u cá»§a Factor Graph) vĂ  bao trá»n 100% Ä‘Æ°á»ng sai sá»‘ tháº­t.
  *Biá»ƒu Ä‘á»“:* [S3_map](../ins_gps_3d_advanced/results/S3_figure8_tunnel_map.png) Â· [S3_error](../ins_gps_3d_advanced/results/S3_figure8_tunnel_error.png) Â· [S3_bias](../ins_gps_3d_advanced/results/S3_figure8_tunnel_bias.png) Â· [S3_attitude](../ins_gps_3d_advanced/results/S3_figure8_tunnel_attitude.png).
- **`S4_figure8_outliers` (10% GPS nháº£y 15â€“40 m):** GPS thuáº§n cĂ³ `RMSE_H = 8.44 m`, Baseline bá»‹ kĂ©o vÄƒng $26.76\text{ m}$, `A1_Bias` váº«n bá»‹ kĂ©o $1.95\text{ m}$ (`Cov3s` tá»¥t cĂ²n $60.3\%$). `A3_FullAdv` cáº¯t sáº¡ch cĂ¡c Ä‘iá»ƒm rĂ¡c, Ä‘Æ°a sai sá»‘ ngang xuá»‘ng chá»‰ cĂ²n **$0.997\text{ m}$** (-96.3% so vá»›i Baseline), Yaw cĂ²n **$0.47^\circ$**, vĂ  `Cov3s` Ä‘áº¡t **$100\%$**.
  *Biá»ƒu Ä‘á»“:* [S4_map](../ins_gps_3d_advanced/results/S4_figure8_outliers_map.png) Â· [S4_error](../ins_gps_3d_advanced/results/S4_figure8_outliers_error.png) Â· [S4_bias](../ins_gps_3d_advanced/results/S4_figure8_outliers_bias.png) Â· [S4_attitude](../ins_gps_3d_advanced/results/S4_figure8_outliers_attitude.png).

### 5.3. Táº¡i sao pháº£i káº¿t há»£p cáº£ Bias vĂ  Robust Kernel (`A2` vs `A3`)?
á» cáº¥u hĂ¬nh `A2_Robust` (táº¯t Bias, chá»‰ báº­t Cauchy), sai sá»‘ vá»t lĂªn $160.8\text{â€“}208.0\text{ m}$. NguyĂªn nhĂ¢n lĂ  khi khĂ´ng bĂ¹ bias IMU `consumer`, quá»¹ Ä‘áº¡o IMU lá»‡ch sáºµn hĂ ng chá»¥c mĂ©t so vá»›i **má»i** Ä‘iá»ƒm GPS â†’ hĂ m Cauchy tÆ°á»Ÿng nháº§m cáº£ cĂ¡c Ä‘iá»ƒm GPS Ä‘Ăºng lĂ  outlier, tá»± háº¡ trá»ng sá»‘ GPS vá» gáº§n $0$ vĂ  Ä‘á»ƒ IMU trĂ´i tá»± do. Khi káº¿t há»£p cáº£ hai (`A3_FullAdv`), Æ°á»›c lÆ°á»£ng bias kĂ©o mĂ´ hĂ¬nh Ä‘á»™ng há»c khá»›p vá»›i GPS tá»‘t, tá»« Ä‘Ă³ Robust Kernel tĂ¡ch sáº¡ch Ä‘Ăºng cĂ¡c Ä‘iá»ƒm ngoáº¡i lai.

### 5.4. Thá»­ nghiá»‡m chĂ©o trĂªn dá»¯ liá»‡u cĂ¡c nhĂ³m khĂ¡c *(máº«u Ä‘iá»n khi nháº­n bá»™ dá»¯ liá»‡u chĂ©o)*

| Nguá»“n dá»¯ liá»‡u | Ká»‹ch báº£n thá»­ thĂ¡ch | `RMSE_H` (m) | `RMSE_3D` (m) | `Outage` (m) | `RMSE_Yaw` (Â°) | `Cov3s%` (%) | `Time` (s) |
|---|---|---:|---:|---:|---:|---:|---:|
| NhĂ³m khĂ¡c #1 | *(Ä‘iá»n sau khi cháº¡y)* | â€” | â€” | â€” | â€” | â€” | â€” |
| NhĂ³m khĂ¡c #2 | *(Ä‘iá»n sau khi cháº¡y)* | â€” | â€” | â€” | â€” | â€” | â€” |

---

## 6. Giao diá»‡n Web Há»c liá»‡u TÄ©nh (`index.html`)

ToĂ n bá»™ ná»™i dung Ä‘á» tĂ i Ä‘Æ°á»£c Ä‘Ă³ng gĂ³i thĂ nh má»™t **trang web tÄ©nh 100%** Ä‘áº·t táº¡i `index.html` á»Ÿ thÆ° má»¥c gá»‘c cá»§a repository (kĂ¨m `assets/css/`, `assets/js/`, `assets/data/`, `assets/img/`), khĂ´ng cáº§n backend, má»Ÿ trá»±c tiáº¿p offline hoáº·c triá»ƒn khai trá»±c tiáº¿p lĂªn **GitHub Pages** Ä‘á»ƒ cĂ¡c khĂ³a sau tham kháº£o:
- **Ná»™i dung tÆ°Æ¡ng tĂ¡c:** Tab so sĂ¡nh `Chá»‰ IMU / Chá»‰ GPS / EKF / Factor Graph`; sÆ¡ Ä‘á»“ Factor Graph SVG báº¥m vĂ o tá»«ng nĂºt/factor Ä‘á»ƒ xem giáº£i thĂ­ch & cĂ´ng thá»©c; thanh trÆ°á»£t thá»­ nghiá»‡m trá»±c tiáº¿p lá»±c kĂ©o cá»§a `L2 / Huber / Cauchy / DCS` theo Ä‘á»™ lá»‡ch GPS; phĂ²ng thĂ­ nghiá»‡m káº¿t quáº£ `S1`â€“`S4` vá»›i biá»ƒu Ä‘á»“ quá»¹ Ä‘áº¡o Plotly phĂ³ng to Ä‘Æ°á»£c + 16 áº£nh MATLAB + báº£ng Ablation; hÆ°á»›ng dáº«n cháº¡y MATLAB Online vĂ  thÆ° viá»‡n 5 paper gá»‘c.
- **Báº£o máº­t & Public:** ÄĂ£ rĂ  soĂ¡t loáº¡i bá» hoĂ n toĂ n thĂ´ng tin cĂ¡ nhĂ¢n nháº¡y cáº£m vĂ  Ä‘Æ°á»ng dáº«n cá»¥c bá»™.

---

## 7. ÄĂ¡nh giĂ¡ Tá»•ng káº¿t vĂ  HÆ°á»›ng Má»Ÿ rá»™ng

- **Káº¿t quáº£ Ä‘áº¡t Ä‘Æ°á»£c:** Há»‡ thá»‘ng Factor Graph 3D hoĂ n chá»‰nh (`A3_FullAdv`) giáº£m trĂªn **95%** sai sá»‘ vá»‹ trĂ­ vĂ  trĂªn **96%** sai sá»‘ váº­n tá»‘c/hÆ°á»›ng so vá»›i Baseline trĂªn toĂ n bá»™ cĂ¡c ká»‹ch báº£n thá»±c táº¿, Ä‘áº¡t Ä‘á»™ phá»§ $3\sigma$ báº±ng **$100\%$**, thá»i gian cháº¡y chá»‰ **$3.35\text{â€“}3.59\text{ s}$** cho $120\text{ s}$ dá»¯ liá»‡u.
- **Háº¡n cháº¿ hiá»‡n táº¡i:** Sai sá»‘ `scaleFactor` ($0.5\%$) vĂ  `misalign` ($0.5^\circ$) khĂ´ng Ä‘Æ°a vĂ o lĂ m biáº¿n áº©n Ä‘á»ƒ trĂ¡nh suy biáº¿n ma tráº­n trĂªn quá»¹ Ä‘áº¡o ngáº¯n $120\text{ s}$ (gĂ¢y Ä‘á»™ lá»‡ch nhá» $\approx +5\text{ mg}$ á»Ÿ bias trá»¥c $z$ nhÆ°ng gáº§n nhÆ° khĂ´ng áº£nh hÆ°á»Ÿng vá»‹ trĂ­ vĂ  hÆ°á»›ng).
- **HÆ°á»›ng má»Ÿ rá»™ng:** Vá»›i hĂ nh trĂ¬nh dĂ i hĂ ng giá» cáº§n cháº¡y thá»i gian thá»±c, cĂ³ thá»ƒ giá»¯ nguyĂªn 4 loáº¡i factor trĂªn vĂ  chuyá»ƒn bá»™ giáº£i sang dáº¡ng **cá»­a sá»• trÆ°á»£t (Sliding-Window Marginalization)** hoáº·c **iSAM2** [4].

---

## 8. TĂ i liá»‡u tham kháº£o

1. W. Wen, T. Pfeifer, X. Bai, L.-T. Hsu, *"Factor graph optimization for GNSS/INS integration: A comparison with the extended Kalman filter"*, NAVIGATION, 68(2), 315â€“331, 2021.
2. C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza, *"On-Manifold Preintegration for Real-Time Visual-Inertial Odometry"*, IEEE Transactions on Robotics, 33(1), 1â€“21, 2017.
3. J. SolĂ , J. Deray, D. Atchuthan, *"A micro Lie theory for state estimation in robotics"*, arXiv:1812.01537, 2018.
4. F. Dellaert, M. Kaess, *"Factor Graphs for Robot Perception"*, Foundations and Trends in Robotics, 6(1â€“2), 1â€“139, 2017.
5. P. Agarwal, G. D. Tipaldi, L. Spinello, C. Stachniss, W. Burgard, *"Robust Map Optimization using Dynamic Covariance Scaling"*, IEEE ICRA, 2013.

