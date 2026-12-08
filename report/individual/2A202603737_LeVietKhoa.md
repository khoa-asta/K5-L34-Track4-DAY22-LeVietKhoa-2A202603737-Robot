# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Lê Viết Khoa  ·  MSSV: 2A202603737  ·  Ngày: 08/12/2026

Số liệu thực nghiệm trong báo cáo được trích trực tiếp từ `src/robot/results.json`, các tệp `src/robot/results/*.csv` và `src/robot/results/ground_choice.json` do mã nguồn nộp sinh ra trên CPU.

## 1. Depth và median scaling

Nguồn số liệu: `src/robot/results.json`, mục `depth.predictors.noisy` (seed `0`, ảnh `240×320`, `69,870` pixel hợp lệ, sai số round-trip `0.0 m`).

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---:|---:|---:|---:|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = `0.1503 m`, `xyz_p95_m` = `0.6909 m` (predictor `noisy`, mục `depth.predictors.noisy.xyz_after_lsq`).

- **Ý nghĩa của `xyz_p95_m`:** Với 95% số pixel hợp lệ, sai số khoảng cách Euclid 3D không vượt quá **`0.6909 m`** (khoảng 69 cm). Lưu ý đây là phân vị thứ 95 chứ **không phải** sai số lớn nhất — vẫn còn 5% số điểm ở đuôi phân bố có sai số lớn hơn `0.6909 m`.
- **Quan sát & cơ chế median scaling:** Predictor `noisy` có sai lệch thang đo toàn cục (nhân `×0.8`) kèm nhiễu 5%, nên ở hàng `none` sai số tương đối là `0.2000` (20%), `RMSE = 1.1610 m`, chỉ `49.93%` pixel đạt `δ1`. Khi nhân hệ số `scale = median(gt) / median(pred) = 1.2671` (xấp xỉ `1 / 0.8`), sai lệch thang đo toàn cục được triệt tiêu nên `AbsRel` giảm xuống `0.0419`, `RMSE` còn `0.2994 m` và `δ1` đạt `0.99997` (`1.0000`). Do đó, nhân median khi chấm giúp tách biệt **chất lượng hình học tương đối** của mô hình khỏi sai lệch tỉ lệ toàn cục.
- **Vì sao số sau median scaling không phản ánh độ chính xác khi chạy thật:** Hệ số `scale` được tính từ `median(gt)` của chính khung hình đang đánh giá (oracle scaling). Khi robot vận hành ngoài thực tế, không có bản đồ depth ground truth dày để tính hệ số này theo từng khung hình; vì vậy độ chính xác metric thực tế khi triển khai mà không có GT phải nhìn vào hàng `none` (`AbsRel = 0.2000`, `RMSE = 1.1610 m`).

## 2. Mô hình tương đối và điểm thưa

Nguồn số liệu: `src/robot/results.json`, mục `depth.predictors.relative.rows` (seed `0`).

| predictor `relative` | AbsRel | δ1 |
|---|---:|---:|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

- **Vì sao `lsq_disparity` tốt hơn hẳn:** Các mô hình depth tương đối (như MiDaS hoặc Depth Anything V2 bản relative) sinh đầu ra dưới dạng **inverse depth (disparity)** chỉ đúng tới một phép biến đổi affine $p \approx \frac{a}{z} + b$ (trong bài giả lập này có $a = 3.0, b = 0.2$ kèm nhiễu 5%). Khi đảo ngược sang depth $1/p \approx \frac{z}{a + b z}$, quan hệ với depth thật $z$ là **phi tuyến** (vì $b \neq 0$). Do đó:
  - `none` gần như vô nghĩa (`AbsRel = 0.7454`, `δ1 = 0.0000`).
  - `median` (chỉ chỉnh một hệ số tỉ lệ) còn `AbsRel = 0.1222` và `RMSE = 0.8510 m`.
  - `lsq_depth` (khớp tuyến tính trên depth) vẫn còn sai số hệ thống rõ (`AbsRel = 0.0786`, `δ1 = 0.9241`).
  - Chỉ `lsq_disparity` khớp $s \cdot p + t \approx 1/z$ đúng với mô hình sinh dữ liệu (thu được `scale = 0.3297 ≈ 1/3`, `shift = -0.0635 ≈ -0.2/3`), đưa `AbsRel` xuống `0.0397` và `δ1 = 0.99997` (`1.0000`), đạt mức nhiễu nền của cảm biến giả lập (`xyz_after_lsq`: `xyz_median_m = 0.1483 m`, `xyz_p95_m = 0.6856 m`).
- **Mô hình metric cần căn chỉnh thế nào:** Mô hình metric đã dự đoán trực tiếp depth theo mét, nên khi báo cáo độ chính xác triển khai thực tế phải dùng hàng `none` (không căn bằng GT). Nếu mô hình metric chỉ bị lệch một hệ số tỉ lệ ổn định giữa các cảnh/camera, chỉ cần nhân một hệ số scale (như `median` scaling) hoặc hiệu chuẩn ngoài tuyến, không cần khớp thêm độ dời `shift` trong không gian disparity.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`src/robot/results.json`, mục `sparse_align.table`, và `src/robot/results/sparse_sweep.csv`; predictor `relative`, trung bình 5 seed `0–4`, chấm trên toàn bộ bản đồ GT dày):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---:|---:|---:|
| gt_dense | 90.98% | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54% | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76% | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88% | 0.0399 | 0.6944 |

- **Quan sát & mật độ thấp nhất chấp nhận được:** Trong thí nghiệm này, giảm lượng điểm neo từ `90.98%` (`69,870` pixel) xuống `7.54%` (`5,790` pixel), `3.76%` (`2,890` pixel) và `1.88%` (`1,440` pixel) chỉ làm `AbsRel` tăng rất nhẹ từ `0.0397` lên `0.0399` (+0.00013) và `xyz_p95_m` gần như giữ nguyên (`0.6929 m` → `0.6944 m`). Do đó, trên dữ liệu giả lập này, mật độ **`1.88%` (`row_step = 24`)** là mật độ thấp nhất vẫn chấp nhận được.
- **Giới hạn thí nghiệm — vì sao kết luận này có thể không giữ trên dữ liệu thật:** (1) Predictor `relative` giả lập tuân theo quan hệ affine toàn cục hoàn hảo kèm nhiễu Gaussian độc lập từng pixel, nên `1,440` điểm neo là quá dư để ước lượng 2 tham số $(s, t)$ với phương sai rất nhỏ; (2) trên dữ liệu thật, mô hình depth đơn ảnh có sai số phi-affine có tương quan không gian theo từng vật thể và mép vật, đồng thời các vòng tia LiDAR thật thường phân bố không đều theo chiều sâu (tập trung ở vài dải độ cao) và dễ có sai lệch hiệu chuẩn extrinsic/thời gian với camera tạo ngoại lai ở biên vật, làm giảm độ ổn định của hồi quy bình phương tối thiểu khi điểm neo quá thưa.

## 3. Ngưỡng mặt đường

Nguồn số liệu: `src/robot/results.json`, mục `sweep.table`, và `src/robot/results/sweep.csv` (trung bình trên tập tuning seed `0–4`; 3 mức `eps` cho cùng kết quả tách mặt đường vì RANSAC chạy trước DBSCAN).

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---:|---:|---:|---:|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

- **Phân tích đánh đổi trên seed `0–4`:**
  - Khi tăng `threshold` từ `0.10 m` lên `0.30 m`, `ground_recall` tăng từ `0.9665` lên `0.9999`, giúp giảm mạnh các cụm mặt đường sót lại (số box dự đoán mỗi khung giảm từ `34.0–82.2` ở `0.10 m` xuống `14.6–21.6` ở `0.30 m`, kéo `F1` tăng từ `0.120–0.231` lên `0.329–0.505`).
  - Đổi lại, mặt phẳng RANSAC dày hơn sẽ xóa ngày càng nhiều điểm thuộc vật thể (`object_points_lost` tăng từ `2.70%` lên `12.91%`) và đặc biệt xóa gần sạch chướng ngại thấp cao `0.2–0.35 m` (`low_obstacle_points_lost` tăng vọt từ `22.86%` lên `97.98%`).
- **Ngưỡng chấp nhận được cho robot phải tránh vật thấp:**
  - **`threshold = 0.30 m` không chấp nhận được** vì xóa mất `97.98%` điểm chướng ngại thấp (robot gần như mù trước gờ/vật thấp dù điểm F1 cao nhất trên nhãn ô tô/người).
  - **`threshold = 0.10 m`** giữ lại nhiều điểm vật thấp nhất (`low_obstacle_points_lost = 22.86%`) nhưng bỏ sót `3.35%` mặt đường, gây bùng nổ box giả (`34.0–82.2` box/khung, `F1 ≤ 0.231`).
  - Hai mức có thể cân nhắc là **`0.15 m`** (nếu đặt an toàn vật thấp lên hàng đầu, giữ được `56.1%` điểm vật thấp nhưng phải chấp nhận nhiều cụm giả `23.6–41.8` box/khung) hoặc **`0.20 m`** (cân bằng tốt hơn: loại `99.57%` mặt đường, giảm mạnh box giả xuống `23.2–26.8` box/khung, vẫn giữ lại `41.3%` điểm chướng ngại thấp và chỉ mất `7.59%` điểm vật thể).

## 4. DBSCAN và box

Nguồn số liệu: `src/robot/results.json`, mục `sweep.table` (seed `0–4`) và `ground_default_heldout` / `ground_tuned_heldout`, cùng `src/robot/results/ground_choice.json` (seed `5–9`).

- **Số box mỗi khung so với số box nhãn:**
  - Trên seed `5–9`, số box nhãn trung bình là `9.2` box/khung, trong khi cấu hình mặc định (`0.15 / 0.6`) tạo tới `38.2` box/khung (gấp ~4.2 lần), cấu hình tự chọn (`0.20 / 0.8`) tạo `20.8` box/khung, và ngay cả cấu hình ít box nhất (`0.30 / 0.8`) vẫn tạo `15.0` box/khung. Trên seed `0–4`, số box dao động từ `14.6` đến `82.2` box/khung.
  - **Nguyên nhân:** (1) Pipeline hình học thuần túy (RANSAC + DBSCAN) không có bộ phân loại ngữ nghĩa, nên mọi cột, bức tường và chướng ngại thấp đều tạo thành cụm/box và bị tính là false positive vì chỉ ô tô và người đi bộ có box nhãn; (2) điểm mặt đường bị sót do mặt đường hơi cong/dốc tạo thêm nhiều cụm giả khi `threshold` nhỏ (`0.10–0.15 m`); (3) tường dài hoặc vật thể ở xa bị tách thành nhiều cụm nhỏ khi `eps` nhỏ.
- **Khi nào DBSCAN gộp 2 vật hoặc tách 1 vật:**
  - **Gộp 2 vật (under-segmentation):** xảy ra khi khoảng cách thực giữa hai vật thể (ví dụ người đi bộ đứng gần ô tô, hai xe đỗ sát nhau, hoặc vật gần tường) nhỏ hơn bán kính `eps` (trên seed `0–4` ở `threshold = 0.10`, tăng `eps` từ `0.6` lên `0.8` làm recall giảm từ `0.7105` xuống `0.6579` do vật bị dính vào cụm mặt đường/vật cạnh nó làm phình box và tụt IoU).
  - **Tách 1 vật (over-segmentation):** xảy ra khi `eps` nhỏ hơn khoảng cách giữa các tia LiDAR trên cùng một vật ở xa hoặc khi vật bị che khuất một phần tạo khoảng trống lớn hơn `eps` (thấy rõ trên seed `0–4`: `eps = 0.4` luôn có recall thấp nhất `0.6316`, thua `0.7105–0.7368` của `eps = 0.6–0.8`).
- **Cách thay đổi `eps` theo khoảng cách:** Mật độ điểm LiDAR giảm theo khoảng cách $r$ vì khoảng cách ngang giữa hai tia kề nhau tăng tuyến tính theo $\Delta s \approx r \cdot \Delta\theta$ (và khoảng cách giữa các vòng tia theo chiều dọc cũng giãn rộng theo $r$). Nếu giữ `eps` cố định, chọn nhỏ sẽ tách vật ở xa còn chọn lớn sẽ gộp vật ở gần; do đó `eps` nên **tăng dần theo khoảng cách** (ví dụ $\text{eps}(r) = \max(\text{eps}_0, k \cdot r)$ hoặc phân cụm theo vùng cự ly / theo khoảng cách góc trong ảnh range view).

## 5. Stereo và ảnh thật

Nguồn số liệu: `src/robot/results.json`, mục `stereo` và `tum`; chi tiết từng khung ở `src/robot/results/stereo_sweep.csv` và `src/robot/results/tum.csv`.

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---:|---:|---:|---:|---:|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

*(Cấu hình chọn trên seed `0–4` theo quy tắc `coverage >= 0.8` và `xyz_p95_m` nhỏ nhất: `numDisparities = 32`, `blockSize = 7`, đạt `coverage = 0.8922`, `AbsRel = 0.0435`, `xyz_p95_m = 0.6845 m`, độ sâu gần nhất đo được $z_{\min} = fB/32 = 0.7794\text{ m}$.)*

| TUM (8 khung thật, `240×320`) | 1 % | 5 % | 10 % |
|---|---:|---:|---:|
| nearest: RMSE / xyz_p95 (m) | 0.1455 / 0.1416 | 0.0917 / 0.0537 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 (m) | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

- **Vì sao ảnh không kết cấu hỏng với SGBM:** SGBM ước lượng disparity bằng cách so khớp cường độ sáng của khối pixel giữa ảnh trái và phải dọc theo cùng một hàng. Trên bề mặt đồng màu phẳng (`texture=False`), mọi vị trí dịch chuyển trên cùng mặt phẳng cho sai khác cường độ gần bằng 0, khiến bộ so khớp không thể xác định điểm tương ứng duy nhất — nhiều pixel bị loại thành `NaN` (`coverage` giảm từ `0.8935` xuống `0.7721`) và các pixel còn lại bị khớp sai nghiêm trọng (`AbsRel` tăng ~6.7 lần lên `0.2884`, `xyz_p95_m` vọt hơn 7 lần lên `4.7306 m`).
- **Vì sao RMSE và `xyz_p95_m` xếp hạng `nearest` và `linear` ngược nhau trên TUM:**
  - **Quan sát thực nghiệm:** Ở cả ba mật độ `1%`, `5%`, `10%`, `linear` luôn có `RMSE` (và `xyz_median_m`: `0.0066/0.0029/0.0023 m` vs `0.0118/0.0051/0.0036 m`) **thấp hơn** `nearest`, nhưng lại có **`xyz_p95_m` cao gần gấp đôi** `nearest` (`0.2621 vs 0.1416 m`, `0.1179 vs 0.0537 m`, `0.0718 vs 0.0329 m`), đồng thời `AbsRel` cũng cao hơn (`0.0302 vs 0.0281`, `0.0146 vs 0.0126`, `0.0102 vs 0.0088`).
  - **Giả thuyết cơ chế:** Trên các bề mặt nghiêng liên tục (bàn, tường, sàn), nội suy tuyến tính tái tạo độ dốc mượt và chính xác hơn bậc thang của `nearest` (giảm `xyz_median_m` và `RMSE`), đồng thời tại bước nhảy chiều sâu lớn ở biên vật, `nearest` có thể chịu sai số toàn phần $\Delta z$ (bình phương lớn đẩy RMSE lên), trong khi `linear` **bắc cầu qua khoảng trống chiều sâu** giữa tiền cảnh và hậu cảnh, tạo ra một dải rộng các điểm "bay" (flying pixels) lơ lửng giữa không trung với sai số lớn kéo phân vị thứ 95 (`xyz_p95_m`) tăng gấp đôi.
  - **Giới hạn bằng chứng:** Thực nghiệm mới đánh giá trên 8 khung tĩnh của một cảnh trong nhà (`freiburg1_xyz`, Kinect v1) và chỉ chấm trên các pixel có GT hợp lệ của Kinect (bản thân Kinect có vùng bóng mất depth quanh mép vật); bảng kết quả tổng hợp cũng chưa tách riêng sai số theo mặt nạ vùng biên so với vùng phẳng.
- **Robot nên tin chỉ số nào:** Với nhiệm vụ điều hướng và tránh va chạm, robot nên ưu tiên **`xyz_p95_m`** hơn `RMSE` trung bình, vì các điểm "bay" từ `linear` tạo vật cản giả giữa không gian trống hoặc làm sai lệch biên chướng ngại vật ở khoảng cách gần.

## 6. Đề xuất và rủi ro

Nguồn số liệu: chọn cấu hình **chỉ dựa trên tập tuning seed `0–4`** (`src/robot/results.json`, mục `sweep.table`), sau đó mới đánh giá cố định trên tập giữ lại seed `5–9` (`src/robot/results.json`, mục `ground_default_heldout`, và `src/robot/results/ground_choice.json`). Không điều chỉnh lại cấu hình sau khi xem kết quả held-out.

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---:|---:|---:|---:|---:|---:|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.2 | 0.8 | 0.3558 | 0.8043 | 0.4933 | 0.6321 |

- **Tiêu chí & lý do chọn trên seed `0–4`:**
  - Cấu hình đạt F1 cao nhất trên seed `0–4` là `threshold = 0.3, eps = 0.8` (`F1 = 0.5045`, `P = 0.3836`, `R = 0.7368`), nhưng lại làm mất tới **`97.98%`** điểm chướng ngại thấp (`low_obstacle_points_lost = 0.9798`) và `12.91%` điểm vật thể. *(Đối chiếu thêm trên seed `5–9` ở `ground_tuned_heldout`: dù đạt `F1 = 0.6116`, nó vẫn xóa mất `92.37%` điểm vật thấp — mất 100% ở seed 7 và 9.)*
  - Do robot phải tránh được chướng ngại thấp, mình đặt tiêu chí chọn trên seed `0–4` là: **tối đa hóa F1 trong nhóm cấu hình giữ `low_obstacle_points_lost < 0.60` và đạt `ground_recall >= 0.99`**. Cặp **`threshold = 0.2, eps = 0.8`** là lựa chọn tốt nhất thỏa tiêu chí này trên seed `0–4`: đạt `F1 = 0.3333` (tăng rõ so với mặc định `0.2186`), đạt mức Recall cao nhất (`0.7368`) và `mean_iou` cao nhất (`0.4779`), loại được `99.57%` mặt đường (`boxes/frame` giảm từ `41.8` xuống `26.0`), đồng thời vẫn giữ lại `41.3%` điểm chướng ngại thấp (`low_obstacle_points_lost = 0.5866`).
  - Khi đánh giá cố định trên tập giữ lại seed `5–9` (`src/robot/results/ground_choice.json`), cấu hình `0.2 / 0.8` đạt **`P = 0.3558`, `R = 0.8043`, `F1 = 0.4933`, `mean_iou = 0.4911`**, giảm mạnh box giả từ `38.2` xuống `20.8` box/khung so với mặc định (`F1 = 0.3122`), đồng thời giữ được `36.8%` điểm chướng ngại thấp (`low_obstacle_points_lost = 0.6321` so với `0.9237` của `0.3 / 0.8`).
- **Rủi ro còn lại khi chuyển sang dữ liệu thật (KITTI / VinFast):**
  1. **Giả định một mặt phẳng toàn cục (RANSAC):** Đường thật có độ dốc biến thiên, lồi lõm, gờ vỉa hè và cầu vượt; một mặt phẳng duy nhất sẽ hoặc xóa mất lề đường/chướng ngại thấp (khi `threshold` lớn) hoặc sót mặt đường tạo box giả (khi `threshold` nhỏ) — thực tế cần phương pháp phân vùng như Patchwork++.
  2. **Box thẳng trục (`yaw = 0`) & không phân loại ngữ nghĩa:** Xe xoay góc chỉ thấy dạng chữ L sẽ bị box AABB bao thừa khoảng không (IoU thấp), và các vật nền thật (cây, biển báo, dải phân cách, tường nhà) tiếp tục tạo rất nhiều false positive nếu thiếu mô hình nhận diện 3D học sâu.
  3. **Mật độ điểm giảm mạnh theo khoảng cách và thời tiết/che khuất:** `eps = 0.8 m` cố định có thể gộp người đi bộ đứng gần nhau hoặc gần xe ở cự ly gần, đồng thời vẫn tách rời xe ở khoảng cách lớn (> 30 m) nơi tia LiDAR rất thưa.

## Bonus (nếu làm)

Chưa thực hiện phần Bonus; bài nộp hoàn thiện đầy đủ phần bắt buộc của nhánh Robot (TODO 1–9, đầy đủ kết quả thực nghiệm và báo cáo).

## Dùng AI

Có sử dụng trợ lý AI trong phạm vi hỗ trợ học tập: giải thích các khái niệm hình học 3D (pinhole back-projection, z-buffer, disparity/stereo, RANSAC + SVD, BEV IoU và ghép Hungary), hướng dẫn triển khai và gỡ lỗi từng TODO 1–9, đối chiếu số liệu từ các tệp kết quả do mã nguồn sinh ra và kiểm tra trước khi nộp. Mọi dòng code và lập luận trong báo cáo đều đã được kiểm tra lại và hiểu rõ để giải thích.
