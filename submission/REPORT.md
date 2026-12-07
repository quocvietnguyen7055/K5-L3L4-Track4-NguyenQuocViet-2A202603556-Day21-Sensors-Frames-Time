# Báo cáo Lab Day 21: Cảm biến, hệ tọa độ và thời gian

MSHV: `2A202603556`. Các số đo dưới đây lấy từ log cá nhân trong `results/`.

## 1. Dự đoán

| # | Dự đoán và lý do |
|---|---|
| 1 | Khi đứng yên, độ lệch còn lại do sai số lắp đặt tương đối giữa LiDAR và camera (xoay và/hoặc tịnh tiến). |
| 2 | Khi robot chạy, đồng hồ/độ trễ ghép đo không khớp khiến cảm biến quan sát robot ở hai pose khác nhau. |
| 3 | Lệch xoay gần như không đổi theo khoảng cách; lệch tịnh tiến giảm xấp xỉ theo 1/Z. |
| 4 | Sai số do trễ thời gian tăng theo vận tốc; cùng một độ trễ, chạy nhanh hơn gây dịch chuyển lớn hơn. |
| 5 | S3 quay tại chỗ đo trễ rõ nhất vì chuyển động góc tạo thay đổi ảnh lớn; S0 đứng yên không quan sát được trễ. |
| 6 | Encoder đáng tin nhất trong 30 giây mất GNSS vì IMU tích lũy bias, còn giữ nguyên GNSS cuối bỏ qua toàn bộ quãng đường. |

## 2. Cảm biến (CP1)

| Luồng | Tần số (Hz) | Khoảng mất mẫu (giây) | Độ cũ p95 lúc có ảnh (ms) |
|---|---:|---|---:|
| Camera | 30.002 | [3.573, 0.067], [12.007, 0.067] | — |
| LiDAR | 10.000 | Không có | 84.201 |
| Odom | 100.000 | Không có | 9.845 |
| GNSS | 10.000 | [11.950, 3.100] | 2051.930 |

Sai số vị trí sau 30 giây mất GNSS: IMU **29.700 m**, encoder **0.320 m**, giữ mẫu GNSS cuối **45.000 m**. Sai số gia tốc bias được tích phân hai lần: độ lệch vận tốc tăng theo thời gian, rồi độ lệch vị trí tăng xấp xỉ `½·bias·t²`.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử | Số đo | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch RMS 11.654 px | Extrinsic LiDAR sai cả hướng lẫn vị trí | Fit `du = a + b/Z` trên các cọc ở S0; phần hằng biểu hiện xoay, thành phần 1/Z biểu hiện tịnh tiến | θ = −0.944°, d = 3.194 cm; RMS trước/sau = 11.654/0.038 px | Hiệu chỉnh yaw và dịch ngang theo fit, cực tiểu RMS lưới | `starter/extrinsics.py`, tạo `results/calib_corrected.json` |
| Khi chạy: lệch chiếu tăng theo chuyển động | Timestamp LiDAR nhận bị trễ so với thời điểm bắt đầu quét | Quét tau trên S1/S2/S3; so độ dịch thế giới ở S1 và S2 | τ = 76.5 ms; khi giả sử τ=0, độ dịch S1/S2 = 0.116/0.059 m (tỷ lệ 1.96, gần tỷ lệ vận tốc 2) | Nội suy pose đúng thời điểm đo và hiệu chỉnh timestamp | `starter/timing.py` |

Hình dẫn chứng: [độ lệch theo độ sâu](../results/fig_cp4_du_vs_Z.png), [cost theo tau](../results/fig_cp5_cost.png).

## 4. Đo được và không đo được

1. Các quan sát chỉ ràng buộc tích hợp `ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L`. Nếu cùng dịch chuyển một frame trung gian, các phép đo tương đối không đổi; do đó không thể quy lỗi riêng cho LiDAR hay camera nếu không có mốc độc lập. Lab giữ `ᴮT_C` cố định và hiệu chỉnh `ᴮT_L` theo quy ước.
2. Cost S0 gần phẳng vì robot đứng yên nên đổi tau không đổi pose tương đối. S2 có đáy thoải do vận tốc thấp, độ nhạy ảnh với tau nhỏ. S3 có đáy nhọn do quay nhanh tạo biến thiên pixel rõ. Trên lưới thô, các RMS tại tau 0 ms lần lượt là S0 0.846, S1 7.700, S2 1.047, S3 125.942 px; tại tau 76.5 ms là S0 0.908, S1 0.921, S2 0.915, S3 1.180 px. Đường cost có trong hình ở trên và `curves.S0`–`curves.S3` của `results/cp5_time.json`.
3. Log đứng yên cho phép nhận diện sai số extrinsic tương đối từ nhiều khoảng cách, nhưng không nhận diện được tau hay kiểm tra động học/deskew. Hiệu chuẩn sau va chạm cần các vật mốc ở nhiều độ sâu, đoạn chạy thẳng với ít nhất hai tốc độ và đoạn quay để làm tau quan sát được; cần odometry/timestamp đồng bộ và đủ chính xác.
4. Tau theo calib ban đầu là **83.75 ms**; ban đầu trừ sau hiệu chỉnh là **7.25 ms**. Extrinsic sai làm phép chiếu nhạy với pose và có thể bị thuật toán fit tau hấp thụ một phần; sửa extrinsic trước làm ước lượng tau giảm về 76.5 ms.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng khi test | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Tọa độ chuẩn hóa không phải `[0.1, 0.05]` với pixel `[720,400]` | Đọc nhầm `cx`, `cy` từ phần tử ngoài đường chéo của K | Dùng `K[0,2]` cho `cx`, `K[1,2]` cho `cy` |
| B2 `frames.chain` | `chain(A,B)` khác `A @ B` | Nhân tích lũy ngược thứ tự | Nhân bên phải lần lượt: `out = out @ T` |
| B3 `frames.R_B_from_C` | Vector optical không đổi đúng sang body, định thức sai quy ước | Dấu của trục y body bị đảo | Dùng hàng `[0,-1,0]` để `y_B = -x_C` |
| B4 `timing.camera_time` | Ghép cặp dùng timestamp nhận thay vì giữa thời điểm đo | Chọn sai cột thời gian camera | Dùng `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. Đúng: đứng yên vẫn có RMS 11.654 px; sau hiệu chỉnh còn 0.038 px.
2. Đúng: ở tau=0, cọc dịch trong thế giới 0.116 m tại S1 và 0.059 m tại S2; hiệu chỉnh tau làm sai lệch nhỏ đi rõ rệt.
3. Đúng: fit cho thành phần xoay −0.944° và dịch ngang 3.194 cm; mô hình fit là `a+b/Z`.
4. Đúng: tỷ số độ dịch S1/S2 là 1.96 trong khi tốc độ lần lượt 1.500 và 0.750 m/s.
5. Đúng: tau=0 cho RMS S3 125.942 px, giảm còn 1.180 px ở tau 76.5 ms; S0 gần như không đổi.
6. Đúng: encoder sai 0.320 m, IMU 29.700 m, giữ GNSS cuối 45.000 m.

## 7. Deskew

RMS tường trước/sau deskew là **0.13966/0.01668 m** (`results/cp5_deskew.json`, 32 vòng quét). Deskew đưa các điểm trong một vòng quét về pose đầu vòng, giảm méo do robot quay trong lúc quét. Nó không sửa sai extrinsic, sai nhãn/đo đạc, hoặc sai lệch thời gian giữa các vòng và cảm biến khác.

## 8. Giới hạn

Đây là log mô phỏng có cọc/tường đứng yên, nhãn LiDAR có sẵn và odometry được coi là chuẩn. Robot thật có nhiễu, rung, trượt bánh, sai số đồng hồ, rolling shutter, vật thể chuyển động và lỗi phát hiện/đo tâm. Vì vậy các số đo ở đây minh họa khả năng phân biệt nguyên nhân trong điều kiện kiểm soát; trên robot thật cần mốc độc lập, đánh giá độ bất định và nhiều lần chạy trước khi áp dụng hiệu chỉnh.
