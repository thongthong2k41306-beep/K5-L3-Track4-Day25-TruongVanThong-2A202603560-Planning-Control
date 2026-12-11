# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên Trương Văn Thông
- MSSV `2A202603560`
- Repo [K5-L3-Track4-Day25-TruongVanThong-2A202603560-Planning-Control](https://github.com/thongthong2k41306-beep/K5-L3-Track4-Day25-TruongVanThong-2A202603560-Planning-Control)

Số đo trong báo cáo lấy từ [results.json](../../src/robot/results.json) và các tệp CSV do mô phỏng NumPy 2D của bài lab sinh ra. Các phép tính hình học và giả thuyết được ghi riêng với số đo.

## 0. Dự đoán so với kết quả

| TN | Dự đoán đã ghi trong `results.json` | Kết quả đo | Đánh giá | Giải thích |
|---|---|---|---|---|
| A | Ở tốc độ 0,6 m/s, tôi dự đoán A* có làm mượt với khoảng nhìn trước 0,3 m sẽ có tỷ lệ tới đích cao nhất trên 5 seed tuning. Làm mượt giảm các đoạn đổi hướng gấp, còn khoảng nhìn trước ngắn giúp robot ít cắt góc khi đường đi sát vật cản. | A* làm mượt với `l_d = 0,3 m` đạt 5/5 trên tuning, đồng hạng về tỷ lệ tới đích với sáu cấu hình khác. Cấu hình này được chọn nhờ thời gian trung bình 13,88 s. Ở `l_d = 1,0 m`, cả bốn planner đều có va chạm. | Đúng về cấu hình được chọn và tỷ lệ tới đích cao nhất. | Ở cùng đường A* thô, khoảng nhìn trước dài hơn đi kèm sai lệch bám đường lớn hơn và khoảng hở giảm. Làm mượt cũng giảm độ cong cực đại trung vị của đường A*. |
| B | Ở tốc độ 0,6 m/s, tôi dự đoán hành lang rộng 0,6 m sẽ có nhiều lượt tới đích hơn với khoảng nhìn trước 0,2–0,4 m so với 0,8–1,4 m. Với khoảng nhìn trước 0,6–0,8 m, tôi dự đoán hành lang rộng 1,2–1,6 m sẽ có nhiều lượt tới đích hơn hành lang rộng 0,6 m, vì hành lang rộng chừa thêm khoảng hở khi pure pursuit cắt góc. | Ở `W = 0,6 m`, `l_d = 0,2–0,4 m` đạt 5/5 tại mỗi mức, còn `l_d = 0,8–1,4 m` đạt 0/5 tại mỗi mức. Ở `l_d = 0,6–0,8 m`, các hành lang rộng 1,2–1,6 m đều đạt 5/5, so với 0/5 ở hành lang 0,6 m. | Cả hai so sánh trong dự đoán đều đúng trên tuning. | Khi bám tâm hành lang, bề rộng lớn hơn cho phép tâm robot lệch xa đường tham chiếu hơn trước khi thân chạm tường. |

## 1. Tay máy và lưới chiếm chỗ

- Phép thử `arm` đo được **117/200** điểm với tới, khớp **117** điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2`. Với `l1 = 0,4 m` và `l2 = 0,3 m`, bán kính với tới nằm trong đoạn từ 0,1 đến 0,7 m. Sai số FK lớn nhất là `5,551 × 10⁻¹⁶ m`.
- Điểm `(x, y) = (0,5 m, 0,2 m)` có hai nghiệm IK. Từ định luật cos, `cos(q2) = (x² + y² − l1² − l2²)/(2l1l2) = 1/6`. Dùng `q2 = ±acos(1/6)` và `q1 = atan2(y, x) − atan2(l2 sin(q2), l1 + l2 cos(q2))` cho nghiệm khuỷu lên `(0,9620, −1,4033) rad` và khuỷu xuống `(−0,2010, 1,4033) rad`.
- Với bán kính làm phồng 0,25 m và ô lưới 0,05 m, bán kính đĩa là `0,25/0,05 = 5` ô. Với vật cản điểm đủ xa mép bản đồ, đếm các độ lệch nguyên `(i, j)` thỏa `i² + j² ≤ 25` cho `11 + 2 × (9 + 9 + 9 + 7 + 1) = 81` ô, tính cả ô gốc. Phần làm phồng gồm bán kính thân robot 0,20 m và biên 0,05 m, nên planner có thể kiểm tra đường đi của tâm robot trên lưới.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref = 0,6 m/s`. Mỗi ô ghi số tới đích / số va chạm trên 5 lượt và thời gian trung bình của các lượt tới đích. Nguồn số liệu là [matrix.csv](../../src/robot/results/matrix.csv) và `matrix.summary_tuning` trong `results.json`.

| Planner | `l_d = 0,3 m` | `l_d = 0,6 m` | `l_d = 1,0 m` | Lập kế hoạch (ms, trung vị) | Độ cong cực đại (1/m, trung vị) |
|---|---|---|---|---:|---:|
| A* | 5 / 0 · 14,28 s | 3 / 2 · 13,52 s | 1 / 4 · 14,25 s | 9,30 | 14,61 |
| A* + làm mượt | 5 / 0 · 13,88 s | 5 / 0 · 14,32 s | 3 / 2 · 13,85 s | 14,26 | 7,77 |
| RRT* | 5 / 0 · 13,98 s | 5 / 0 · 14,38 s | 4 / 1 · 15,29 s | 144,16 | 5,82 |
| RRT* + làm mượt | 5 / 0 · 13,91 s | 5 / 0 · 14,33 s | 3 / 2 · 13,90 s | 147,85 | 6,67 |

- **Kết quả eval.** A* làm mượt với `l_d = 0,3 m` được chọn trên tuning. Ở `v_ref = 0,6 m/s`, cấu hình này tới đích **5/5**, thời gian tới đích trung bình **11,390 s**, CTE RMS trung vị **0,029 m** và khoảng hở nhỏ nhất tính từ mép thân robot **0,069 m**. Các chỉ số lấy từ `matrix.summary_eval`.
- **Chi phí lập kế hoạch.** Trên 5 bản đồ tuning ở cấu hình thô, A* mất trung vị 9,30 ms và mở rộng trung vị 1.174 ô (`n_expanded`). RRT* mất trung vị 144,16 ms, khoảng `144,16/9,30 ≈ 15,5` lần thời gian của A*, với trung vị 945 nút (`n_nodes`). RRT* tiếp tục lấy mẫu, kiểm tra đoạn nối và nối lại cây trong ngân sách 1.500 vòng. Số ô được mở rộng và số nút được giữ trong cây đo hai loại công việc khác nhau.
- **Cơ chế va chạm.** Với seed tuning `6181816061942539057`, A* dùng cùng đường tham chiếu ở `v_ref = 0,6 m/s`. Tăng `l_d` từ 0,3 lên 1,0 m làm CTE cực đại tăng từ 0,131 lên 0,483 m và khoảng hở nhỏ nhất giảm `0,0721 − (−0,0160) = 0,0881 m`. Khoảng hở âm tương ứng tâm robot cách vật cản khoảng `0,20 − 0,0160 = 0,184 m` ở trạng thái va chạm. Số đo phù hợp với giả thuyết pure pursuit nhắm xa hơn qua góc cua, kéo quỹ đạo về phía vật cản. Trên 5 seed tuning, làm mượt A* giảm trung vị độ cong cực đại khoảng `(14,61 − 7,77)/14,61 ≈ 47%`. Tại `l_d = 1,0 m`, số lượt va chạm của A* giảm từ 4/5 xuống 2/5 sau làm mượt.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Đường tham chiếu là tâm hành lang, `v_ref = 0,6 m/s`. Mỗi ô tuning ghi số lượt tới đích trên 5. Cột eval ghi kết quả của cấu hình đã chọn riêng cho mỗi bề rộng. Nguồn là [phase.csv](../../src/robot/results/phase.csv) và các bảng `phase.summary_tuning`, `phase.summary_eval` trong `results.json`.

| `W` (m) / `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn (m) | Eval |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 2 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

- **Ranh giới đo được.** Trên lưới tuning, `l_d ≲ W − 0,2 m` mô tả vùng đạt 5/5. Tại `W = 0,6 m`, tỷ lệ giảm từ 5/5 ở `l_d = 0,4 m` xuống 0/5 ở `0,6 m`. Tại `W = 1,2 m`, tỷ lệ giảm từ 5/5 ở `1,0 m` xuống 2/5 ở `1,2 m`. Tại `W = 1,4 m`, tỷ lệ giảm từ 5/5 ở `1,2 m` xuống 4/5 ở `1,4 m`. Dữ liệu tại `W = 1,6 m` xác nhận 5/5 đến mức lớn nhất đã thử là `1,4 m`.
- **Giải thích hình học.** Tâm robot có thể lệch tối đa `W/2 − 0,20 m` khỏi đường tâm trước khi thân chạm tường. Trong mô hình đơn giản của một góc vuông, giả sử tâm robot và điểm nhìn trước nằm trên hai nhánh, cùng cách đỉnh cua một đoạn `a = l_d/√2`. Nếu robot giữ nguyên độ cong từ lệnh pure pursuit tại thời điểm đó, nó đi theo cung tròn bán kính `a` và lệch tâm đường khoảng `a(1 − 1/√2) ≈ 0,207 l_d` ở giữa cua. Với `W = 0,6 m`, khoảng lệch cho phép là `0,6/2 − 0,20 = 0,10 m`. Mô hình ước tính độ lệch khoảng 0,083 m ở `l_d = 0,4 m` và 0,124 m ở `l_d = 0,6 m`, phù hợp với chiều chuyển từ 5/5 sang 0/5 trong bảng. Đây là phép tính cho một góc lý tưởng với lệnh lái cố định, còn mô phỏng cập nhật lệnh ở 20 Hz.
- **Kiểm tra phạm vi của quan hệ.** Có thể thử lại trên cùng seed với hành lang có góc gắt hơn. Giữ `v_ref = 0,6 m/s` và cùng lưới `W × l_d`, rồi so sánh mức `l_d` lớn nhất đạt 5/5 ở từng `W`. Thay riêng góc cua sẽ giúp kiểm tra vai trò của hình học đường.
- **Quy tắc chọn.** `l_d` được chọn tăng từ 0,4 lên 1,2 m khi `W` tăng từ 0,6 lên 1,4 m. Ở `W = 1,6 m`, cả `l_d = 1,2 m` và `1,4 m` đều đạt 5/5 trên tuning, nhưng thời gian tới đích trung bình lần lượt là 18,65 s và 18,73 s, nên `choose` giữ 1,2 m. Tổng kết quả eval là **30/30** lượt tới đích trên sáu bề rộng.

## 4. Giới hạn

1. Mô phỏng NumPy 2D dùng robot tròn bán kính 0,20 m, mô hình unicycle ở 20 Hz và kiểm tra va chạm theo khoảng cách. Trượt bánh và động lực học của robot thật nằm ngoài phạm vi phép đo.
2. Hai thí nghiệm dùng một tốc độ tham chiếu `0,6 m/s`. Tốc độ khác có thể thay đổi sai lệch bám đường do giới hạn tốc độ quay và gia tốc của bộ mô phỏng.
3. Mỗi cấu hình có năm seed tuning. TN B dùng lưới với bước 0,2 m cho cả `W` và `l_d`, nên dữ liệu cho biết ranh giới giữa các mức đã thử. Vị trí ranh giới giữa hai mức còn cần đo thêm.

Một diffusion planner có thể sinh waypoint với phân bố độ cong và khoảng hở khác, nên thứ hạng theo tỷ lệ tới đích hay thời gian trong TN A có thể thay đổi khi đưa đường đó vào cùng bộ điều khiển. Trong TN B, đường bám được cố định là tâm hành lang, nên kết quả của thiết lập hiện tại không phụ thuộc planner. Nếu dùng waypoint học được thay cho tâm hành lang, cần kiểm tra khoảng hở, độ cong và chạy lại vòng kín để đo ranh giới mới. [Tài liệu thảo luận của lab](../../docs/READING.md#1-diffusion-planner-học-cả-quỹ-đạo-thay-vì-viết-luật)

## 5. Bonus

### Bản đồ LiDAR tự dựng và lập lại kế hoạch

Trên 5 seed tuning, với `l_d = 0,6 m` và `v_ref = 0,6 m/s`, robot tới đích **4/5**, **5/5**, **4/5**, **5/5** lần lượt ở mức nhiễu LiDAR **0**, **0,02**, **0,05** và **0,10 m**. Số lượt va chạm tương ứng là 1, 0, 1 và 0. Ở cùng điều kiện trong TN A, A* thô có bản đồ đạt 3/5, còn A* làm mượt, RRT* và RRT* làm mượt đều đạt 5/5. Bonus thay đổi cả nguồn bản đồ và việc lập lại kế hoạch định kỳ, nên bảng này mô tả hiệu năng của từng cấu hình đầy đủ. Bốn mức nhiễu trên năm seed cũng chưa đủ để suy ra một xu hướng theo độ nhiễu. [Số liệu quét nhiễu](../../src/robot/results/noise.csv)

Ở seed `18022769661311007233` và nhiễu **0 m**, lượt chạy báo `collision` ở **10,90 s**, khoảng hở nhỏ nhất **−0,00289 m** sau **11 lần lập kế hoạch**. Một giả thuyết là pure pursuit cắt góc trên đường do A* tạo từ các điểm LiDAR tích lũy, khiến thân robot lấn mép vật cản dù đường qua các ô được đánh dấu trống. Có thể kiểm bằng cách ghi lại bản đồ làm phồng, đường A* và quỹ đạo thực ngay trước thời điểm chạm, rồi so khoảng hở của hai đường ở cùng đoạn cua.

### Ranh giới khi bám đường A*

Ở `v_ref = 0,6 m/s`, trên cùng 5 seed tuning và cùng lưới `W × l_d`, bám đường A* đạt **42/210** lượt tới đích, so với **141/210** khi bám tâm hành lang. Đường A* đạt 5/5 ở mọi bề rộng đã thử khi `l_d = 0,2 m`. Ở `l_d = 0,4 m`, tỷ lệ đến đích dao động từ 0/5 đến 4/5 theo bề rộng. Từ `l_d = 0,6 m` trở lên, mỗi cấu hình A* đạt 0/5. Khi bám tâm, mức lớn nhất đạt 5/5 tăng từ `0,4 m` ở `W = 0,6 m` đến `1,4 m` ở `W = 1,6 m`. [Số liệu so sánh](../../src/robot/results/phase.csv)

Ở `W = 1,2 m` và `l_d = 0,4 m`, bám tâm đạt 5/5 với khoảng hở nhỏ nhất `0,310 m`. Bám A* đạt 1/5 và có khoảng hở nhỏ nhất `−0,006 m`, dù CTE RMS trung vị của hai cách bám đều khoảng `0,03 m`. Số đo này phù hợp với giả thuyết A* có thể chọn đường tham chiếu sát cạnh trong của góc cua để rút ngắn quãng đường, khiến robot còn ít khoảng hở khi cắt góc. CTE ở đây được đo theo đường tham chiếu tương ứng của từng cách bám.

**Nhật ký chạy lại.** TN B chạy lần thứ hai bằng `phase --astar` để bổ sung 210 lượt tuning bám đường A* theo yêu cầu bonus. Lưới tuning bám tâm và kết quả eval của các cấu hình đã chọn vẫn trùng lần đầu. [Nhật ký thí nghiệm](../../src/robot/results/runs.csv)

### Biểu đồ TN B

![Hai lưới màu so sánh số lượt tới đích khi bám tâm hành lang và bám đường A*, theo bề rộng hành lang và khoảng nhìn trước](../../src/robot/figures/phase_comparison.png)

Mỗi ô ghi số lượt tới đích trên 5 seed tuning. Hai lưới dùng chung thang màu và tốc độ tham chiếu 0,6 m/s. Để vẽ lại, cài `matplotlib` trong môi trường ảo và chạy `python figures/plot.py` từ `src/robot`. [Mã vẽ biểu đồ](../../src/robot/figures/plot.py)

## Ghi nhận hỗ trợ

Dùng ChatGPT Codex để thiết lập môi trường, triển khai TODO 1–7 và bonus LiDAR, soạn hai dự đoán trước thí nghiệm, chạy phép thử bổ sung với đường A*, vẽ biểu đồ, trích số liệu, kiểm tra phép tính và soạn báo cáo. Các tài liệu sử dụng gồm README nhánh Robot, mẫu báo cáo và phần đọc thêm của bài lab. Số liệu được lấy từ tệp kết quả do chương trình sinh ra.
