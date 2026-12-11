# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Vu Van Truong
- MSSV: 2A202603910
- Repo: https://github.com/Sz3RO/K5-L3-Track4-DAY25-VuVanTruong-2A202603910-AV

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng trong AV-SIM. Trễ actuator là phần bọc ngoài của lab (`av_lab/delay.py`, hàng đợi FIFO `n = round(τ / 0,05)` bước), không phải tính năng của AV-SIM gốc. Khi so sánh hay xếp hạng, tôi ghi rõ **metric** và **điều kiện** (tốc độ m/s, trễ s).

Ký hiệu: L = 2,8 m (trục cơ sở), `δ` góc lái, `τ` trễ actuator, `l_d` khoảng nhìn trước của pure pursuit.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | 3/3 bãi đỗ thành công; R_min = 4,57 m (0,219 1/m) nhỏ hơn khả năng bám cung bo 3 m (0,333 1/m) nên xe không quay kịp cung bo, nhưng `kappa_max` ≈ 0,33 < 0,40 nên đường vẫn hợp lệ; bám ở 1,5 m/s chỉ cắt góc vài chục cm; độ dài 40–60 m. | `n_ok` = 3/3. `max_curvature` 0,334 / 0,248 / 0,333 1/m. Độ dài 40,1 / 34,2 / 45,2 m. `max_cte` khi bám 0,34 / 0,20 / 0,85 m. | Đúng phần chính (3/3, độ cong ≈ 0,33). Sai một phần: seed 3 cắt góc 0,85 m (không phải "vài chục cm"); bãi seed 2 chỉ dài 34,2 m (< 40 m). | Cung bo 3 m đòi `δ = atan(L/3) = 0,75 rad` > `δ_max = 0,55 rad`, nên trên mỗi cung xe chạy bán kính ≥ 4,57 m và lệch ra ngoài. Seed 3 có hai góc cua gần nhau nên lệch tích luỹ tới 0,85 m; biên làm phồng 2 ô (2 m) vẫn đủ để không va chạm. |
| A | Stanley hỏng trước: ở 30 m/s trễ 0,2 s (và 0,3 s) không hoàn thành, 23 m/s trễ 0,2 s sát biên, 0,3 s hỏng; 15 m/s hoàn thành mọi mức trễ. Cơ chế: vòng sai số hướng của Stanley có độ lợi v/L, mất ổn định khi `v·τ > πL/2 = 4,4 m`. Pure pursuit với `l_d = 0,5 v` có độ lợi hướng 4 1/s, chịu được tới ~0,39 s: hoàn thành cả 12 lượt. | Stanley `completed` = 0 ở 23 m/s và 30 m/s từ τ = 0,2 s; ở 15 m/s hoàn thành tới τ = 0,2 s, hỏng ở τ = 0,3 s. Pure pursuit hoàn thành mọi tốc độ ở τ ≤ 0,2 s, **hỏng ở cả 3 tốc độ khi τ = 0,3 s** (off_road). | Đúng: Stanley hỏng trước (ở τ = 0,2 s, 23 và 30 m/s, trong khi pure pursuit còn chạy). Sai hai chỗ: Stanley ở 15 m/s cũng hỏng ở 0,3 s; pure pursuit không qua được τ = 0,3 s. | Ngưỡng `τ_crit = πL/(2v)` ở 15 m/s là 0,293 s < 0,3 s, nên chính công thức của tôi đã báo trước lượt này; tôi đọc sai biên. Với pure pursuit tôi chỉ xét vòng hướng; vòng đầy đủ (có sai số ngang) là hệ bậc 2 với `ω_c ≈ 4,4 rad/s`, độ dự trữ pha 65,5°, mà τ = 0,3 s làm trễ pha 75,5° (tính ở mục 2), nên mất ổn định ở mọi tốc độ. |
| B | `tune` chọn `k_lat` lớn (1,5 hoặc 2,5) vì cả 9 cặp đều 4/4 và `k_lat` lớn cho CTE rms trung vị nhỏ hơn (~0,25 m, chủ yếu do một lần đổi làn). Eval ở trễ 0 và 0,1 s: 4/4, CTE rms ~0,25 m, `jerk_max_settled` ~6 m/s³. Ở trễ 0,2 và 0,3 s: 0/4, vì xe chạy 22–23 m/s nên `v·τ` = 4,4–6,9 m vượt `πL/2`; `k_lat`, `k_soft` không đổi độ lợi vòng hướng. | Chọn `k_lat` = 2,5, `k_soft` = 1,0 (CTE rms trung vị 0,243 m ở τ = 0,1 s, tuning). Eval: τ = 0: 4/4, CTE rms 0,243 m, `jerk_max_settled` 6,03 m/s³; τ = 0,1 s: 4/4, 0,243 m, 7,1 m/s³; τ = 0,2 s và 0,3 s: 0/4, off_road, `progress_frac` 0,079 và 0,057. | Đúng toàn bộ: tham số, khoảng số, 0/4 ở τ ≥ 0,2 s. | Ở τ = 0,2 s xe rời đường sau ~79 m (`progress_frac` 0,079), đúng lúc đổi làn đầu bài ở ~22 m/s: `τ_crit = πL/(2·22) = 0,20 s`. Chênh CTE rms giữa 9 cặp tham số chỉ 0,243–0,264 m vì phần lớn CTE do lần đổi làn (quỹ đạo bậc 5), không do Stanley. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở 2,8 m: R = L / tan(δ_max) = 2,8 / tan(0,55) = 2,8 / 0,6131 = **4,57 m**, tức độ cong 1/4,57 = **0,219 1/m**.
- So với bán kính fillet 3 m của `plan_parking` và giới hạn độ cong 0,40 1/m của bãi đỗ: cung bo 3 m có độ cong 0,333 1/m, **lớn hơn** 0,219 1/m mà xe quay được, nên xe không bám đúng cung được: để đi cung 3 m cần `δ = atan(2,8/3) = 0,75 rad` > 0,55 rad. Giới hạn 0,40 1/m của `check_path` rộng hơn khả năng thật của xe, nên "đường hợp lệ" chưa đủ; phép thử thật là lượt bám `follow`. Xe vẫn tới đích vì cung bo ngắn (chỉ góc cua) và biên làm phồng 2 m nuốt được phần cắt góc.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích | `max_cte` khi bám (m) |
|---|---|---|---|---|---|
| 17806957122545489861 | Có | 0,334 | 40,1 | Có, không va chạm, 26,75 s | 0,34 |
| 5956311153474480022 | Có | 0,248 | 34,2 | Có, không va chạm, 23,0 s | 0,20 |
| 5445168743596693215 | Có | 0,333 | 45,2 | Có, không va chạm, 30,3 s | 0,85 |

Nhận xét: 3/3 bãi thành công (`parking.n_ok` = 3). Hai bãi có `max_curvature` ≈ 0,333 1/m = 1/3 m, đúng bằng cung bo 3 m, và chính hai bãi này có `max_cte` bám lớn hơn (0,34 m và 0,85 m) so với bãi seed 5956311153474480022 (0,248 1/m, `max_cte` 0,20 m), vì ở đó fillet tìm được cung rộng hơn. Bước tắt đường (chỉ giữ điểm khi đoạn thẳng nối tiếp vẫn trống, có kiểm cả hai bên lệch 0,3 m) giảm đường A* bậc thang thành vài đoạn thẳng, nên chỉ còn vài góc cần bo.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (4684021652415262362), `results/delay_sweep.csv`. "hỏng" = off_road; CTE rms của lượt hỏng chỉ tính phần đã chạy.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,0017 | ok / 0,0013 | ok / 0,0014 | hỏng / 0,365 |
| pure pursuit | 23 | ok / 0,0047 | ok / 0,0018 | ok / 0,0025 | hỏng / 0,477 |
| pure pursuit | 30 | ok / 0,0080 | ok / 0,0028 | ok / 0,0042 | hỏng / 0,486 |
| Stanley | 15 | ok / 0,0556 | ok / 0,0556 | ok / 0,0558 | hỏng / 0,387 |
| Stanley | 23 | ok / 0,0804 | ok / 0,0804 | hỏng / 0,326 | hỏng / 0,325 |
| Stanley | 30 | ok / 0,0954 | ok / 0,0954 | hỏng / 0,330 | hỏng / 0,328 |

Biểu đồ: `src/av/figures/delay_cte.png` (vẽ bằng `src/av/figures/plot.py` từ `results/delay_sweep.csv`).

- **Luật hỏng trước:** Stanley, ở τ = 0,2 s với 23 m/s và 30 m/s (`completed` = 0, `progress_frac` 0,47 và 0,44), trong khi pure pursuit ở cùng tốc độ và τ = 0,2 s vẫn hoàn thành với CTE rms 0,0025 m (23 m/s) và 0,0042 m (30 m/s). Ở τ = 0,3 s cả hai luật đều hỏng ở cả 3 tốc độ.
- **Cơ chế.** Quãng xe đi trong thời gian trễ `v·τ`: 23 m/s × 0,2 s = **4,6 m**; 30 m/s × 0,2 s = **6,0 m**; 15 m/s × 0,2 s = 3,0 m; 15 m/s × 0,3 s = 4,5 m. Khoảng nhìn trước của pure pursuit `l_d = max(4, 0,5 v)` = **7,5 m** (15 m/s), **11,5 m** (23 m/s), **15 m** (30 m/s). Stanley đo sai số ở **trục trước, chỉ L/2 = 1,4 m trước tâm xe**, tức gần như không nhìn trước.
  - *Stanley (suy luận, kiểm bằng số đo).* Số hạng `e_ψ` có độ lợi 1: `δ ≈ −ψ`. Với mô hình xe đạp, tốc độ quay thân `ψ̇ ≈ (v/L)·δ`, nên vòng hướng là một khâu tích phân có độ lợi `v/L` cộng trễ τ. Vòng này mất ổn định khi trễ pha `(v/L)·τ` vượt π/2, tức **`v·τ > πL/2 = 4,4 m`**, hay `τ_crit = πL/(2v)`: 0,293 s ở 15 m/s, 0,191 s ở 23 m/s, 0,147 s ở 30 m/s. Đối chiếu bảng: 15 m/s chạy được ở 0,2 s (3,0 m < 4,4 m) và hỏng ở 0,3 s (4,5 m > 4,4 m); 23 m/s và 30 m/s hỏng ở 0,2 s (4,6 m và 6,0 m > 4,4 m) nhưng chạy ở 0,1 s (2,3 m và 3,0 m). Cả 6 ô Stanley khớp dự báo. Độ lợi `v/L` tăng theo tốc độ, nên Stanley chịu trễ kém dần khi đi nhanh.
  - *Pure pursuit (suy luận, kiểm bằng số đo).* Với `l_d = 0,5 v`, thời gian nhìn trước `l_d / v = 0,5 s` không đổi, nên động học vòng kín không phụ thuộc tốc độ: tuyến tính hoá `δ ≈ 2L(−e − l_d ψ)/l_d²` cho `ë + 4ė + 8e = 0` (ω_n = 2,83 rad/s, ζ = 0,71). Hàm truyền vòng hở `4(s + 2)/s²`; tần số cắt từ `16(ω² + 4) = ω⁴` là ω_c = 4,39 rad/s, độ dự trữ pha 180° − 180° + atan(4,39/2) = **65,5°**. Trễ thêm pha `ω_c·τ`: τ = 0,2 s → 50,3° < 65,5° (ổn định), τ = 0,3 s → **75,5° > 65,5°** (mất ổn định), `τ_crit ≈ 1,143/4,39 = 0,26 s` ở **mọi** tốc độ. Bảng đo khớp: pure pursuit hoàn thành ở τ = 0,2 s và hỏng ở τ = 0,3 s ở cả 15, 23, 30 m/s. Diễn đạt bằng quãng: pure pursuit "nhìn" trước 0,5 s, còn trễ 0,3 s ăn mất 60% quãng đó (`v·τ / l_d` = 4,5/7,5 = 9/15 = 0,6).
  - Tóm lại: trễ làm luật lái phản ứng với sai số của `v·τ` mét trước. Khi quãng đó lớn so với khoảng hình học mà luật dùng để "dự báo" (1,4 m của Stanley, `l_d` của pure pursuit), lệnh sửa sai tới lúc sai số đã đổi dấu, nên mỗi lần sửa lại đẩy xe xa hơn và dao động lớn dần tới khi xe ra khỏi đường.
- **Độ êm:** so bằng `jerk_max_settled`, không bằng `jerk_max`, vì khi có trễ `n` bước đầu hàng đợi chỉ phát lệnh 0 (xe trôi thẳng), rồi lệnh thật đầu tiên tới như một bước nhảy, khiến `jerk_max` cả lượt khoảng 36–40 m/s³ với mọi luật lái. `jerk_max_settled` bỏ 1 s đầu. Ví dụ ở 30 m/s, τ = 0: `jerk_max_settled` = 7,90 m/s³ giống hệt nhau cho pure pursuit, Stanley và MPC, tức jerk đó đến từ vòng tốc độ (tăng tốc từ 20 lên 30 m/s rồi giảm theo giới hạn vào cua), không từ luật lái. Ở 23 m/s, τ = 0,2 s, Stanley (đang dao động) có `jerk_max_settled` = 449,6 m/s³, còn pure pursuit 1,39 m/s³.

## 3. Controller cao tốc (TN B)

Không chạy lại lượt nào: `results/runs.csv` có đúng một lượt `park`, `sweep-delay --mpc`, `tune`, `eval --safety`, mỗi lượt sau dự đoán tương ứng, cùng commit `15a2531`.

Thiết kế controller (`Controller` trong `solution.py`):
- Chọn làn kiểu "giữ phải": khi có xe chậm chắn trước (`blocked_ahead`) thì thử vượt bên trái, nếu không an toàn thì bên phải (`lane_is_safe`); khi không bị chắn thì về làn phải nếu làn đó trống và không có xe chậm hơn. Sau mỗi lần đổi làn có thời gian chờ `T + 3 s`.
- Kế hoạch ngang: `quintic_lane_change` từ `d` hiện tại, `ḋ0 = v sin(e_ψ)` tới tâm làn đích, `T = max(t_lc, min_duration(Δd))` = max(4,5; 3,81) = 4,5 s với Δd = 3,7 m. `min_duration(3,7)` bị giới hạn bởi jerk ngang: `(60·3,7/4)^(1/3) = 3,81 s` > `sqrt(10/√3·3,7/2) = 3,27 s` (giới hạn gia tốc).
- Bám: Stanley trên đường tham chiếu `d(t)` đã lập (lấy mẫu quanh trục trước) cộng feed-forward `atan(L·κ)`; tốc độ bằng `speed_command` của scaffold. Tôi hạ giới hạn jerk dọc của scaffold xuống `j_brake` = 4, `j_up` = 2,5 m/s³ (mặc định 6 / 4) vì ACC "rung" theo nhiễu nhận thức khi đi cạnh xe chậm ở làn bên. Lựa chọn này làm trên seed phát triển 11–18 (không phải seed tuning hay eval), trước khi chạy `tune`.
- Hệ quả: trên các seed đã chạy, xe chỉ đổi làn **một lần** (sang làn phải lúc đầu) rồi giữ làn phải tới đích, vượt cả xe cắt làn và xe tải đứng yên ở làn giữa.

- Tham số chọn trên seed tuning ở trễ 0,1 s: `k_lat` = **2,5**, `k_soft` = **1,0**. Lý do (theo `tune.csv`): cả 9 cặp đều hoàn thành 4/4, nên `tune` xếp theo CTE rms trung vị; cặp (2,5; 1,0) và (2,5; 2,0) cùng 0,243 m, nhỏ nhất, (0,8; 4,0) lớn nhất 0,264 m. Khoảng chênh nhỏ (0,021 m) vì phần lớn CTE rms là độ lệch có chủ đích trong lúc đổi làn (metric đo tới tâm làn gần nhất), không phải sai số bám.
- Seed eval ở trễ 0 (trung vị 4 seed, `eval.quality.medians`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0,243 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6,03 | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,10 | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 51,45 | | |

Thêm: `min_gap` trung vị 1,50 m (khoảng cách ngang khi đi cạnh xe tải và xe cắt làn ở làn bên), tốc độ trung bình 19,5 m/s.

- Ở trễ 0,1 s: 4/4 hoàn thành, CTE rms trung vị 0,243 m, `jerk_max_settled` trung vị 7,1 m/s³, gia tốc ngang lớn nhất trung vị 1,38 m/s². Ở trễ 0,2 s: **0/4**, cả 4 lượt off_road, `progress_frac` 0,079 (tức sau khoảng 79 m), CTE rms trung vị 1,045 m. Ở trễ 0,3 s: **0/4**, off_road, `progress_frac` 0,057, CTE rms trung vị 0,988 m. Vì sao: controller bám bằng Stanley nên chịu đúng giới hạn ở mục 2. Xe xuất phát 20 m/s và tăng lên ~22 m/s trong lần đổi làn đầu bài; ở 22 m/s `τ_crit = πL/(2·22) = 0,20 s`, `v·τ` = 4,4 m (τ = 0,2 s) và 6,6 m (τ = 0,3 s), bằng hoặc vượt `πL/2 = 4,4 m`. Dao động bắt đầu ngay trong lần đổi làn (bước thay đổi tham chiếu ngang kích thích vòng) và lớn dần, xe ra khỏi đường trước 100 m. `k_lat` và `k_soft` chỉ đổi số hạng sai số ngang `atan(k e/(k_soft + v))`; số hạng hướng (độ lợi 1, vòng `v/L`) giữ nguyên, nên không cặp nào trong lưới quét cứu được τ = 0,2 s. Vậy tham số tốt nhất ở trễ 0,1 s **không** còn dùng được ở trễ 0,2 s: không phải do chọn sai tham số, mà do cấu trúc luật lái không có khoảng nhìn trước để bù `v·τ`.

Biểu đồ: `src/av/figures/eval_delay.png`.

## 4. Giới hạn

1. **Chỉ là mô phỏng.** Mô hình xe đạp động học (không trượt lốp, không động lực học bánh lái ngoài giới hạn 1,2 rad/s và ±0,55 rad), trễ là FIFO thuần (`n = round(τ / 0,05)` bước, không có động học bậc nhất của motor). Ngưỡng `τ_crit` tôi tính (0,19 s cho Stanley ở 23 m/s, 0,26 s cho pure pursuit) là của mô hình này, không suy ra cho xe thật.
2. **Một seed đường cho TN A, lưới trễ thô.** Không có xe khác thì đường giống nhau cho mọi seed, nên mỗi ô của TN A là một lượt chạy. Lưới chỉ có 0 / 0,1 / 0,2 / 0,3 s, nên ngưỡng hỏng thật nằm đâu đó giữa hai mức đo (ví dụ Stanley 23 m/s giữa 0,1 và 0,2 s); con số `τ_crit` là suy luận từ mô hình tuyến tính, chưa được đo trực tiếp ở 0,15 hay 0,25 s.
3. **TN B có 4 seed eval và một họ kịch bản.** CTE rms 0,243 m < 0,30 m phụ thuộc vào việc xe chỉ đổi làn một lần (theo ước tính của tôi, mỗi lần đổi làn 3,7 m trong 4,5 s đóng góp khoảng 0,23 m CTE rms trên một lượt ~50 s). Kịch bản buộc đổi làn 2–3 lần sẽ vượt ngưỡng dù luật bám không đổi. Ngoài ra, việc giữ làn phải là lựa chọn hành vi chứ không phải bám tốt hơn. Safety filter cũng không biết trễ (xem mục 5).

Thảo luận diffusion planner: kết quả TN A **không** đổi nếu thay planner bằng diffusion, vì cái hỏng ở τ = 0,2–0,3 s là vòng bám (Stanley / pure pursuit + trễ), không phải quỹ đạo: trên đường trống quỹ đạo tham chiếu chỉ là tâm làn, mà Stanley vẫn hỏng ở 23 m/s, τ = 0,2 s. Một diffusion planner thậm chí có thể làm xấu hơn nếu quỹ đạo sinh ra có độ cong hay jerk lớn hơn quỹ đạo bậc 5 (kích thích vòng mạnh hơn). Nó chỉ giúp nếu planner hoặc controller tính đến trễ (dự báo trạng thái trước `τ` như MPC có bù trễ ở mục 5, vốn hoàn thành mọi ô). Trước khi gửi quỹ đạo diffusion cho xe, tôi sẽ kiểm như `check_path`: độ cong ≤ giới hạn xe quay được (0,219 1/m, không chỉ 0,40), gia tốc ngang và jerk ngang, không va chạm với dự báo xe khác, và có quỹ đạo dự phòng viết tay khi kiểm không đạt.

## 5. Bonus

- **MPC** (`sweep-delay --mpc`, cùng đường trống, `results/delay_sweep.csv`). MPC không bù trễ hỏng giống Stanley: ở τ = 0,2 s và 0,3 s `completed` = 0 ở cả 15, 23, 30 m/s (ở 15 m/s, τ = 0,2 s, MPC hỏng trong khi Stanley (CTE rms 0,056 m) và pure pursuit (0,0014 m) còn chạy), vì MPC tối ưu trên trạng thái hiện tại nhưng lệnh tới chậm τ. Ở τ ≤ 0,1 s MPC có CTE rms 0,011–0,016 m, nhỏ hơn Stanley (0,056–0,095 m) ở cùng tốc độ nhưng lớn hơn pure pursuit (0,0013–0,008 m). **MPC có bù trễ** (`comp_delay = τ`, dự báo sai số qua các lệnh đã gửi nhưng chưa tác dụng) hoàn thành **cả 9 ô** τ = 0,1 / 0,2 / 0,3 s × 15 / 23 / 30 m/s, CTE rms 0,014–0,029 m; ví dụ ở 30 m/s, τ = 0,3 s: MPC bù trễ CTE rms 0,029 m, `jerk_max_settled` 10,5 m/s³, trong khi pure pursuit và Stanley đều off_road. Cái giá: `jerk_max_settled` của MPC bù trễ cao hơn pure pursuit ở cùng điều kiện (23 m/s, τ = 0,2 s: 10,7 so với 1,39 m/s³). Điều này khẳng định cơ chế ở mục 2: bù đúng quãng `v·τ` là đủ để vòng ổn định.
- **Safety filter** (`eval --safety`, cùng tham số `k_lat` = 2,5, `k_soft` = 1,0, 4 seed eval). Có filter, controller **hoàn thành 4/4 ở mọi mức trễ**: τ = 0,2 s CTE rms trung vị 0,263 m, τ = 0,3 s 0,429 m (không filter: 0/4 ở cả hai mức). Cơ chế: kẹp `|δ| ≤ atan(a_lat_max L / v²)` (≈ 0,016 rad ở 23 m/s) chặn biên độ dao động, nên vòng Stanley không phân kỳ mà thành dao động bị chặn (filter kẹp 652–868 bước trên ~1000 bước ở τ = 0,2–0,3 s, gia tốc ngang lớn nhất trung vị 3,25 và 3,33 m/s², vẫn > 3,0 vì kẹp tính trên lệnh, còn xe nhận lệnh chậm). Đổi lại: (a) ở τ = 0, `jerk_max_settled` trung vị tăng từ 6,03 lên **80,4 m/s³** vì nhánh phanh theo TTC (< 3 s) thay gia tốc bằng mức giảm tốc cần thiết trong một bước (1–2 bước phanh mỗi lượt), không có giới hạn jerk; CTE rms ở τ = 0 gần như không đổi (0,243 cả hai); (b) ở τ = 0,3 s CTE rms 0,429 m vượt ngưỡng 0,30 m: filter giữ xe trên đường nhưng không làm bám tốt. Filter không biết trễ, nên lệnh phanh nó tính cũng tới chậm τ; một CBF thiết kế cho hệ không trễ không còn đảm bảo an toàn khi trễ 0,2 s.
- **Trình bày:** `src/av/figures/delay_cte.png` (CTE rms theo trễ, mỗi luật một đường, mỗi tốc độ một ô; chấm rỗng = không hoàn thành) và `src/av/figures/eval_delay.png` (CTE rms trung vị và số seed hoàn thành theo trễ, có và không có safety filter). Script: `src/av/figures/plot.py`, chỉ đọc `results/*.csv`.
- Mức thử thách: không làm (chưa có mã eval của Key Coach).

## Ghi nhận hỗ trợ

Dùng trợ lý AI Claude Code (Anthropic) để: viết code các khối TODO 1–7 và hai bonus trong `src/av/av_lab/solution.py`, viết `src/av/figures/plot.py`, chạy các lệnh `predict` / `park` / `sweep-delay --mpc` / `tune` / `eval --safety` / `verify.py`, và soạn nháp báo cáo này (gồm các phép tính ổn định `τ_crit`). Tôi đọc lại code và báo cáo trước khi nộp. Tài liệu: README, RULES, RUBRIC của lab, `docs/READING.md`, mã AV-SIM trong `src/av/avsim/` (chỉ đọc API, không gọi các hàm lập kế hoạch có sẵn).
