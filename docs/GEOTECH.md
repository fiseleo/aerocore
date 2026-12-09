# 大地工程與營建材料的計算（0.48）

純 Java、可離線呼叫，給 hdfv 0.31 的土木工程用：基礎、擋土、邊坡、滲流（`api.geotech`），碎石、水泥窯、混凝土配比（`api.construction`）。
土的性質沿用 `api.earthmoving.Material`（c、φ、密度、UCS，見 [EARTHMOVING.md](EARTHMOVING.md)）；哪一格是什麼土、安全係數取多少、遊戲裡怎麼處理，是呼叫者的。

## 基礎（`Foundation`）

| 項目 | 內容 |
| --- | --- |
| 承載力 | q_ult = c N_c s_c d_c + q N_q s_q d_q + ½ γ B N_γ s_γ d_γ（q = γD）。三種方法：Terzaghi（N_q = e^(2(3π/4 − φ/2)tan φ) / (2cos²(45° + φ/2))、N_c = (N_q − 1)cot φ、φ = 0 時 5.7、N_γ 用 Coduto 的擬合；方形 1.3c、0.4γB，圓形 1.3c、0.3γB）、Meyerhof（Prandtl–Reissner 的 N_q、N_γ = (N_q − 1)tan 1.4φ，形狀與深度係數）、Vesic（N_γ = 2(N_q + 1)tan φ，形狀與深度係數） |
| 偏心荷載 | Meyerhof 的有效寬度 B' = B − 2e_B、L' = L − 2e_L；荷載出了基礎就是 0 |
| 沉陷 | 彈性半空間的立即沉陷 S = qB(1 − ν²)/E·I_f（剛性方形 0.88、柔性方形中心 1.12、條形中心 2）；`typicalModulusPa` 依材料給典型 E（Bowles 表 2-8 的中間值） |

## 土壓力（`EarthPressure`）

- 靜止 K_0 = 1 − sin φ（Jaky）；Rankine K_a = tan²(45° − φ/2)、K_p = tan²(45° + φ/2)；Coulomb（牆背傾角 θ、牆面摩擦 δ、回填坡度 α）。
- `thrust`：一面牆每公尺的主動推力與作用高度，含凝聚力的張力裂縫（裂縫內不受拉）、上載 q、地下水（水下土用浮重，另加水壓）。

## 邊坡（`SlopeStability`）

- Bishop 簡化法：地面是一條折線（x 橫越邊坡、y 向上），單一種土（c、φ、γ）與孔隙水壓比 r_u；試算圓切出 60 片，
  F = Σ[cb + (W − ub)tan φ]/m_α ÷ Σ W sin α，m_α = cos α(1 + tan α tan φ/F)，固定點疊代（m_α 下限 0.2，坡趾的陡片）。往 +x 或 −x 滑都可以。
- `criticalCircle`：圓心格點 × 半徑格點找最小 F，再在最佳點附近細化兩次；太淺的滑動（最深處小於給定深度）略過。
- `infiniteSlope`：無限邊坡 c/(γz cos²β tan β) + (1 − r_u/cos²β)tan φ/tan β。

## 滲流（`Seepage`）

- Lane 加權潛變比 C_w = (ΣL_v + ΣL_h/3)/H 與各種土的安全值（極細砂 8.5 到極硬黏土 1.6）。
- 臨界坡降 i_c = γ'/γ_w。
- 壩底揚壓力（USACE EM 1110-2-2100）：從上游水頭線性降到下游；排水孔線（距上游 x_d、效率 E）把那裡的水頭降到 H_t + (1 − E)(H_h − H_t)(L − x_d)/L。回傳每公尺的合力與它距上游端的位置。

## 營建材料（`api.construction`）

| 類別 | 內容 |
| --- | --- |
| `Crushing` | Bond 第三理論 W = 10 W_i(1/√P80 − 1/√F80) kWh/t，功指數表（石灰石 11.61、生料 10.57、熟料 13.49、石膏 8.16、花崗岩 14.39、玄武岩 20.41…）；Gaudin–Schuhmann 粒徑分布與篩分比例 |
| `CementKiln` | 熟料氧化物的 LSF、SM、AM；Bogue 礦物組成（ASTM C150）；各礦物的水化熱（Lerch & Bogue：C₃S 500、C₂S 260、C₃A 866、C₄AF 420 J/g）；煅燒 CO₂（每 kg CaO 0.785 kg）；生料／熟料 1.55；窯型的燃料（濕法 5.9、長乾法 4.6、預熱器 3.6、預熱加預分解 3.2 GJ/t）；水泥 = 熟料加約 5 % 石膏 |
| `MixDesign` | ACI 211.1 絕對體積法：用水量與含氣量（表 6.3.3）、水灰比（Abrams 定律擬合表 6.3.4(a)：無輸氣 A = 121.8 MPa、B = 14.17，輸氣 101.6 MPa、15.38，15～40 MPa 的列都在 1 MPa 以內）、粗骨材的乾搗體積（表 6.3.6）、砂補足 1 m³。`of`：任一批料反算每 m³ 的組成、強度、坍度（同一張表反查）與密度；`adiabaticRiseK`：絕熱溫升 |

150 mm 骨材在 150～175 mm 坍度的那一格原表空白，用相鄰兩列外插（140、135 kg）。

## 驗證

- `GeotechTest`：Das 的承載力係數表（Terzaghi φ 20°：N_c 17.69、N_q 7.44；Meyerhof φ 30°：30.14、18.40、15.67；Vesic N_γ 22.40；φ = 0 的 5.14 與 5.7）；
  方形基礎在砂上的 Terzaghi 值；不排水黏土 5.14c；偏心折減；Rankine 1/3、3、K_0 0.5；Coulomb φ 30°、δ 20° 的 0.2973；6 m 牆的 ½γH²K 在 H/3；
  裂縫深度與有裂縫的推力；地下水；乾砂 2:1 邊坡的臨界圓接近 tan φ/tan β；φ = 0 時 Bishop 等於直接積分的 cLR/(Wd)（1 %）；揚壓力的梯形與排水孔。
- `ConstructionTest`：Bond 例題（石灰石 10 mm → 75 µm 12.25 kWh/t）；典型熟料的 Bogue 組成（C₃S 64.7、C₂S 12.8、C₃A 9.0、C₄AF 8.5）、LSF 0.961、CO₂ 0.53 t/t；
  Abrams 擬合 ACI 的兩張表；一個 30 MPa、19 mm、坍度 75～100 mm 的配比：205 kg 水、粗骨材 0.64 × 乾搗密度、體積正好 1 m³，反算回同樣的強度與坍度。
