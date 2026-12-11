# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên Nguyễn Tuấn Quang
- MSSV `2A202603392`
- [Fork GitHub](https://github.com/quangbg004/K5-L3-Track4-DAY25-NguyenTuanQuang-2A202603392-AV)

Các số đo lấy từ [results.json](../../src/av/results.json) và [các bảng CSV](../../src/av/results/) do mã nộp sinh ra. Mọi lượt chạy dùng mô phỏng AI20K-AV-SIM.

## 0. Dự đoán so với kết quả

| TN | Dự đoán ghi trước trong `results.json` | Kết quả đo | Đối chiếu và giải thích |
|---|---|---|---|
| C | Ở 1,5 m/s, dự đoán 2/3 bãi tới đích không va chạm. Lối hẹp có thể buộc giảm độ làm phồng, cắt góc ít hơn và hạ bán kính bo, khiến độ cong đo trên 1 m có thể vượt 0,40 1/m ở ít nhất một bãi. | 3/3 bãi tới đích không va chạm ở tốc độ đặt 1,5 m/s. Độ cong lớn nhất là 0,393 1/m. | Sai với kết quả cuối. Trong bãi hẹp, đoạn thẳng vào ô giữ xe đúng hướng đỗ. Làm mượt các khúc gắt còn lại giúp đường đạt ngưỡng 0,40 1/m. |
| A | Ở tốc độ đặt 30 m/s, dự đoán Stanley mất hoàn thành trước pure pursuit tại trễ từ 0,2 s vì phản hồi dựa vào sai số trục trước đã cũ, trong khi pure pursuit nhìn trước khoảng 15 m; khi đó xe có thể đã đi 6 m nếu giữ tốc độ đặt. | Ở 30 m/s và trễ 0,2 s, Stanley rời đường, CTE rms 0,335 m. Pure pursuit tới đích, CTE rms 0,027 m. | Đúng tại ô dự đoán. Stanley cũng rời đường tại 23 m/s và trễ 0,2 s. Điểm nhìn trước giúp pure pursuit phản ứng sớm với cung đường sắp tới. |
| B | Với tốc độ đặt 23 m/s, dự đoán cấu hình chọn ở trễ 0,1 s vẫn hoàn thành 4/4 seed eval tại 0,2 s nhưng CTE rms trung vị tăng; tại 0,3 s số lượt hoàn thành giảm vì phản hồi Stanley và lệnh đổi làn tới sau khi xe đã tiến thêm khoảng 6,9 m ở tốc độ đặt. | Ở 23 m/s, từ trễ 0,1 lên 0,2 s, số lượt tới đích giảm từ 4/4 xuống 0/4 và CTE rms trung vị tăng từ 0,239 lên 1,021 m. Ở 0,3 s vẫn 0/4, CTE rms 1,001 m. | Đúng về chiều tăng CTE tại 0,2 s, sai về mốc mất hoàn thành. Dao động lái đã đủ lớn để xe rời đường ngay ở mức trễ 0,2 s. |

## 1. Động học và đỗ xe (TN C)

Ở góc lái tối đa 0,55 rad và trục cơ sở 2,8 m, bán kính quay tại trục sau là `R = L/tan(δ_max) = 2,8/tan(0,55) ≈ 4,567 m`. Độ cong giới hạn tương ứng là `1/R ≈ 0,219 1/m`. Cung bo danh nghĩa 3 m có độ cong 0,333 1/m, nằm dưới ngưỡng chấm hình học 0,40 1/m và vượt khả năng bám chính xác một cung tròn bán kính 3 m của trục sau. Lượt bám ở tốc độ đặt 1,5 m/s kiểm tra xe có đi hết đường trong khoảng trống thực tế của bãi hay không.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích | Va chạm |
|---|---|---:|---:|---|---|
| `16210026780347037546` | Có | 0,333 | 36,989 | Có | Không |
| `16287459780536647340` | Có | 0,333 | 33,016 | Có | Không |
| `9038813769492011554` | Có | 0,393 | 31,564 | Có | Không |

Ở tốc độ đặt 1,5 m/s, xe đi hết cả ba đường với CTE lớn nhất từng lượt trong khoảng 0,341–0,350 m. Bãi `9038813769492011554` có đường ngắn nhất trong ba bãi, 31,564 m, đồng thời có độ cong cực đại lớn nhất, 0,393 1/m. Ở bãi này, A* tìm đường tới một điểm trước ô đỗ để giữ đoạn vào ô thẳng, rồi planner kiểm tra lại footprint và độ cong sau khi làm mượt.

## 2. Trễ actuator (TN A)

Đường trống, seed tuning đầu tiên `10984481351299249895`. Mỗi ô ghi trạng thái hoàn thành và CTE rms (m). Tốc độ trong bảng là tốc độ đặt.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---:|---|---|---|---|
| Pure pursuit | 15 | Tới đích / 0,015 | Tới đích / 0,015 | Tới đích / 0,015 | Rời đường / 0,372 |
| Pure pursuit | 23 | Tới đích / 0,023 | Tới đích / 0,023 | Tới đích / 0,023 | Rời đường / 0,443 |
| Pure pursuit | 30 | Tới đích / 0,029 | Tới đích / 0,027 | Tới đích / 0,027 | Rời đường / 0,525 |
| Stanley | 15 | Tới đích / 0,056 | Tới đích / 0,056 | Tới đích / 0,056 | Rời đường / 0,309 |
| Stanley | 23 | Tới đích / 0,080 | Tới đích / 0,080 | Rời đường / 0,387 | Rời đường / 0,321 |
| Stanley | 30 | Tới đích / 0,095 | Tới đích / 0,095 | Rời đường / 0,335 | Rời đường / 0,324 |

- **Mức trễ đầu tiên gây mất hoàn thành.** Tại 23 và 30 m/s, Stanley rời đường ở 0,2 s, còn pure pursuit hoàn thành ở 0,2 s và rời đường ở 0,3 s. Tại 15 m/s cả hai hoàn thành qua 0,2 s rồi cùng rời đường ở 0,3 s.
- **Hình học và phản hồi.** Giữ 30 m/s trong 0,2 s đồng nghĩa xe đi thêm `v·τ = 30 × 0,2 = 6 m`. Pure pursuit chọn một điểm ở phía trước khoảng `l_d = max(4; 0,5 × 30) = 15 m` dọc theo đường, nên lệnh tính từ trạng thái cũ vẫn chứa thông tin đường phía trước. Stanley đo lệch ngang ở trục trước, cách tâm xe 1,4 m, và dùng tiếp tuyến gần điểm đo. Sau 6 m, sai số ngang và hướng có thể đã đổi dấu. Lệnh sửa sai tới muộn có thể đẩy xe qua quỹ đạo và làm dao động lớn dần. Đây là cách giải thích từ cấu trúc phản hồi và số đo, với quãng đường tính ở tốc độ đặt.
- **Độ êm.** Trễ được thêm bằng hàng đợi FIFO ở `av_lab/delay.py`, bên ngoài AV-SIM. Tại 30 m/s và trễ 0,2 s, pure pursuit có `jerk_max` 40,0 m/s³ và `jerk_max_settled` 8,16 m/s³. Giá trị cả lượt chịu ảnh hưởng của bước nhảy khi lệnh đầu tiên tới sau đoạn xe chạy trớn. Sau khi bỏ 1 giây đầu, `jerk_max_settled` của Stanley cùng điều kiện là 697,15 m/s³, đi kèm việc xe rời đường.

## 3. Controller cao tốc (TN B)

### Quỹ đạo và chọn tham số

Đổi làn 3,7 m với đa thức bậc 5 xuất phát và kết thúc ở trạng thái ngang tĩnh. Từ gia tốc ngang cực đại `(10/√3)·|D|/T²` và jerk ngang cực đại `60·|D|/T³`, hai cận dưới của thời gian là 3,268 s với giới hạn 2,0 m/s² và 3,814 s với giới hạn 4,0 m/s³. `min_duration` lấy giá trị lớn hơn để thỏa cả hai bất đẳng thức. Cận lớn hơn đạt dấu bằng, và hai cận cùng đạt dấu bằng nếu chúng trùng nhau. Controller còn lấy tối đa với thời gian đổi làn mặc định 4,5 s.

Ở tốc độ đặt 23 m/s và trễ 0,1 s, cả 9 cấu hình trong [tune.csv](../../src/av/results/tune.csv) đều hoàn thành 4/4 seed tuning. Cặp được chọn là `k_lat = 2,5` và `k_soft = 1,0` vì có CTE rms trung vị thấp nhất, 0,241186 m. Cặp `(2,5; 2,0)` có CTE rms trung vị 0,241529 m trong cùng điều kiện. Eval dùng đúng cặp đã chọn.

### Đánh giá

Các chỉ số dưới đây lấy từ `eval.quality` trên 4 seed eval, tốc độ đặt 23 m/s và trễ 0 s.

| Chỉ số | Đo được | Ngưỡng | Đạt |
|---|---:|---:|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms trung vị (m) | 0,241 | ≤ 0,30 | Có |
| `jerk_max_settled` trung vị (m/s³) | 6,196 | ≤ 8 | Có |
| Gia tốc ngang lớn nhất, trung vị (m/s²) | 1,144 | ≤ 3,0 | Có |
| Thời gian hoàn thành trung vị (s) | 51,775 | — | — |

| Trễ (s) | Hoàn thành | Tiến độ trung bình | CTE rms trung vị (m) | Kết thúc |
|---:|---:|---:|---:|---|
| 0,0 | 4/4 | 100% | 0,241 | Tới đích |
| 0,1 | 4/4 | 100% | 0,239 | Tới đích |
| 0,2 | 0/4 | 7,59% | 1,021 | Rời đường |
| 0,3 | 0/4 | 5,54% | 1,001 | Rời đường |

Ở 23 m/s, quãng đường danh nghĩa trong thời gian trễ là 4,6 m tại 0,2 s và 6,9 m tại 0,3 s. Khi bám quỹ đạo đổi làn, sai số tại trục trước và hướng tham chiếu thay đổi theo vị trí. Phản hồi có gain được chọn ở 0,1 s khuếch đại lệnh sửa sai đã cũ khi tăng trễ, phù hợp với CTE rms tăng và việc cả bốn lượt rời đường sớm ở 0,2 s. CTE rms giảm từ 1,021 m ở 0,2 s xuống 1,001 m ở 0,3 s trong các lượt kết thúc sớm hơn, đồng thời tiến độ trung bình giảm từ 7,59% xuống 5,54%.

### Tái lập

Lượt thử đầu phát hiện đường của một bãi vượt ngưỡng độ cong và xe va chạm khi bám. Sau khi sửa planner đỗ xe, chạy `python run_lab.py all --mssv 2A202603392` để toàn bộ bảng dùng cùng mã nguồn. Sau khi thêm hai hàm bonus, chạy lại `python run_lab.py all --mpc --safety --mssv 2A202603392` để đồng bộ mã và sinh các lượt bổ sung. Cả hai lượt `eval` đều dùng tham số được chọn từ lượt `tune` ngay trước đó. Ba dự đoán được giữ nguyên. [Nhật ký chạy](../../src/av/results/runs.csv)

## 4. Giới hạn

1. Mô phỏng dùng mô hình xe đạp 20 Hz, hàng đợi trễ cố định và giới hạn góc lái. Kết luận áp dụng cho cấu hình mô phỏng đã chạy. Xe thật còn chịu biến thiên độ trễ và động lực học lốp.
2. TN A dùng một seed trên cùng một tuyến đường trống, ba tốc độ đặt và bốn mức trễ cách nhau 0,1 s. Khoảng 0,1–0,2 s chỉ định vị sự mất hoàn thành của Stanley ở 23 và 30 m/s trong lưới đã đo.
3. TN B dùng bốn seed eval trong cùng kịch bản cao tốc ở tốc độ đặt 23 m/s. CTE đo theo tâm làn gần nhất nên tính cả độ lệch trong lúc xe chủ động đổi làn. Ở các lượt rời đường, CTE rms chỉ bao phủ đoạn xe đã chạy.

### Thảo luận diffusion planner

Quỹ đạo sinh bởi diffusion vẫn cần controller thực thi khi lệnh lái có trễ. Nếu giữ nguyên quỹ đạo, tốc độ và controller của TN A, cơ chế sai số cũ tác động qua hàng đợi vẫn còn. Khi quỹ đạo mới có độ cong biến thiên chậm hơn hoặc cho phép giảm tốc trước cua, lệnh lái có thể thay đổi chậm hơn. Khi đó ngưỡng mất bám cần được đo lại trên quỹ đạo mới. [Tài liệu thảo luận](../../docs/READING.md)

## 5. Bonus

### MPC và bù trễ

MPC tối ưu chuỗi 15 lệnh lái với bước 0,1 s trên mô hình sai số ngang và sai số hướng. Hàm mục tiêu phạt sai số bám, độ lệch khỏi góc lái theo độ cong và độ thay đổi lệnh lái. Mỗi bước gradient kẹp chuỗi lệnh theo giới hạn góc và tốc độ đổi góc. Bản bù trễ dùng các lệnh đang chờ trong hàng đợi để dự báo trạng thái tại lúc lệnh mới bắt đầu tác dụng.

Mỗi ô ghi trạng thái hoàn thành / CTE RMS (m) / `jerk_max_settled` (m/s³), đường trống, tốc độ đặt 23 m/s. [Dữ liệu TN A](../../src/av/results/delay_sweep.csv)

| Luật | Trễ 0,1 s | Trễ 0,2 s | Trễ 0,3 s |
|---|---|---|---|
| Pure Pursuit | Tới đích / 0,023 / 1,18 | Tới đích / 0,023 / 1,26 | Rời đường / 0,443 / 302,71 |
| Stanley | Tới đích / 0,080 / 1,30 | Rời đường / 0,387 / 535,17 | Rời đường / 0,321 / 411,96 |
| MPC | Tới đích / 0,016 / 7,20 | Rời đường / 0,335 / 248,00 | Rời đường / 0,362 / 233,93 |
| MPC bù trễ | Tới đích / 0,019 / 9,44 | Tới đích / 0,024 / 10,68 | Tới đích / 0,028 / 12,03 |

Ở trễ 0,3 s, MPC bù trễ tới đích ở cả ba tốc độ đặt 15, 23 và 30 m/s, với CTE RMS lần lượt 0,021, 0,028 và 0,031 m. Ba bộ điều khiển còn lại đều rời đường ở cả ba tốc độ tại mức trễ này. Ở 23 m/s và trễ 0,2 s, hai luật tới đích là MPC bù trễ và Pure Pursuit. CTE RMS gần nhau, 0,024 và 0,023 m, còn jerk sau giây đầu của MPC bù trễ cao hơn, 10,68 so với 1,26 m/s³.

![CTE RMS theo độ trễ actuator cho ba tốc độ đặt](../../src/av/figures/cte_theo_tre.png)

Biểu đồ dùng thang log cho CTE RMS và đánh dấu × ở lượt rời đường. Có thể tạo lại từ CSV bằng `python figures/plot.py` trong `src/av/` với Matplotlib.

### Safety filter

Filter kẹp góc lái theo tốc độ hiện tại và tăng phanh khi thời gian va chạm dự kiến nhỏ hơn 3 s. Giá trị phanh bổ sung giới hạn ở −6 m/s² và giữ nguyên lệnh phanh mạnh hơn của controller nếu đã có.

Các giá trị CTE RMS và jerk là trung vị theo bốn seed eval ở tốc độ đặt 23 m/s. [Dữ liệu TN B](../../src/av/results/eval.csv)

| Trễ (s) | Hoàn thành, không / có filter | CTE RMS (m), không / có filter | `jerk_max_settled` (m/s³), không / có filter |
|---:|---|---|---|
| 0,0 | 4/4 / 4/4 | 0,241 / 0,241 | 6,20 / 6,20 |
| 0,1 | 4/4 / 4/4 | 0,239 / 0,243 | 6,63 / 6,63 |
| 0,2 | 0/4 / 4/4 | 1,021 / 0,255 | 461,50 / 74,81 |
| 0,3 | 0/4 / 4/4 | 1,001 / 0,420 | 473,69 / 95,39 |

Ở 23 m/s và trễ 0,2–0,3 s, filter tăng số lượt tới đích và giảm mạnh CTE RMS lẫn jerk trung vị. Các lượt rời đường kết thúc sớm, nên số đo của chúng chỉ phản ánh đoạn đã chạy. Ở trễ 0,1 s, cả hai cấu hình đều tới đích và filter làm CTE RMS trung vị tăng nhẹ từ 0,239 lên 0,243 m. Với filter ở trễ 0,3 s, jerk trung vị vẫn là 95,39 m/s³ và gia tốc ngang lớn nhất trung vị là 3,31 m/s². Kẹp góc dựa trên tốc độ tại lúc tính lệnh, còn khi lệnh ra khỏi FIFO xe có thể đã chạy ở tốc độ khác.

## Ghi nhận hỗ trợ

Codex đọc hướng dẫn, triển khai TODO 1–7, MPC và safety filter, soạn và ghi ba dự đoán trước thí nghiệm, xử lý trường hợp đỗ xe ở lối hẹp, chạy thí nghiệm, vẽ biểu đồ và soạn báo cáo từ kết quả. Tài liệu sử dụng gồm README, checkpoint, scaffold của lab và các mục diffusion planner và safety filter trong bài đọc.
