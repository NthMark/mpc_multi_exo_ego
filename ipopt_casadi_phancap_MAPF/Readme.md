# Mô phỏng Centralized NMPC đa robot (Pygame + CasADi)

Bộ mô phỏng minh họa cho bài báo *"Tối ưu hóa quỹ đạo thời gian thực chống bế tắc cho
hệ thống đa robot dựa trên NMPC tập trung và hợp nhất thị giác toàn cục - cục bộ"*.
Giải **đúng bài toán tối ưu PT.(16)** trong bài (động học unicycle, ràng buộc mềm
robot–robot và robot–vật cản, hàm phạt bất đối xứng ρ có cổng theo ngưỡng τ, ràng
buộc Δu, Multiple-Shooting) — chỉ khác backend giải so với bản triển khai thật.

## Vì sao không dùng acados trực tiếp?

acados cần biên dịch mã C và cấu hình solver riêng cho từng cấu trúc bài toán — không
phù hợp để đóng gói gọn trong một demo Pygame chạy trên nhiều máy khác nhau. Thay vào
đó, `nmpc_core.py` dùng **CasADi + IPOPT** để giải cùng một NLP (cùng biến, cùng ràng
buộc, cùng hàm mục tiêu). Điểm khác biệt duy nhất về mặt thuật toán: IPOPT ở đây giải
hội tụ đầy đủ mỗi bước (hoặc giới hạn số vòng lặp qua tham số `ipopt_max_iter`, xem
bên dưới), thay vì đúng 1 vòng lặp SQP-RTI tách pha prepare/feedback như acados thật.
Cơ chế Warm-start dịch chuyển chân trời (Algorithm 3) và tham số `U_prev` cho ràng
buộc Δu(0) (Algorithm 1) vẫn được giữ nguyên như bài báo. **Số liệu thời gian giải in
ra trong quá trình chạy CHỈ mang tính tham khảo (CasADi/IPOPT trên Python), không thể
dùng để thay cho benchmark thời gian thực trên ROS 2 + acados + phần cứng thật.**

Phát hiện đáng chú ý trong quá trình xây dựng: khi IPOPT hội tụ **đầy đủ**, nhiễu số
học đôi khi tự phá vỡ được thế đối xứng ngay cả khi tắt ρ, khiến ablation "trông như
không khác biệt" một cách giả tạo. Kịch bản 5 dùng `ipopt_max_iter=2` để tái hiện
đúng chế độ giới hạn vòng lặp gần với RTI thật — đây mới là điều kiện mà ρ thực sự
cần thiết.

## Cài đặt

```bash
pip install pygame casadi numpy matplotlib
```

## Cấu trúc file

| File | Vai trò |
|---|---|
| `nmpc_core.py` | Xây dựng & giải bài toán (16) bằng CasADi/Opti (dùng chung mọi kịch bản) |
| `simulator.py` | Vòng lặp mô phỏng: trạng thái thật vs. trạng thái đo (có thể nhiễu) |
| `visualization.py` | Vẽ Pygame: robot có hướng, quỹ đạo nét đứt, marker đích, vật cản, HUD |
| `run_utils.py` | Vòng lặp chạy dùng chung + tự động lưu ảnh snapshot |
| `scenario1_square_swap.py` | 4 robot đổi chỗ hình vuông theo đường chéo |
| `scenario2_corridor_swap.py` | 2 robot đối đầu hoán đổi vị trí trong hành lang hẹp |
| `scenario3_static_obstacles.py` | 4 robot băng qua vật cản tĩnh |
| `scenario4_vision_noise.py` | Bơm nhiễu Gaussian vào tọa độ đo (mô phỏng rung camera) |
| `scenario5_asymmetric_ablation.py` | *(đề xuất thêm)* So sánh có/không có ρ — minh chứng Contribution 3 |

## Chạy

```bash
python3 scenario1_square_swap.py            # có cửa sổ Pygame trực quan
python3 scenario1_square_swap.py --headless  # chỉ xuất ảnh, không cần màn hình (vd: server/SSH)
```

Phím tắt khi có cửa sổ: `SPACE` tạm dừng/tiếp tục, `ESC`/đóng cửa sổ để thoát sớm.

Mỗi kịch bản tự động lưu ảnh PNG vào `outputs/` theo mốc bước (`..._t0.png`,
`..._step015.png`, ..., `..._final.png`) — chọn ảnh phù hợp để ghép thành hình nhiều
panel kiểu Fig.5–10 trong bài báo gốc (dùng `\subfloat` hoặc `subcaption` trong LaTeX).

Tham số riêng từng kịch bản:
```bash
python3 scenario2_corridor_swap.py --width 0.9        # hành lang hẹp hơn (khó hơn)
python3 scenario4_vision_noise.py --base obstacles --std_xy 0.08
python3 scenario5_asymmetric_ablation.py --show       # xem trực tiếp thay vì chỉ xuất ảnh
```

## Gợi ý kịch bản mở rộng (chưa triển khai, nếu bạn cần thêm)

- **6 robot lục giác** (đối chiếu trực tiếp với Scenario 3 của Salimi-Lafmejani — quy
  mô m=6 để bàn về khả năng mở rộng của phương pháp tập trung).
- **Watchdog mất tín hiệu**: tạm ngắt việc cập nhật đo lường giữa chừng để minh họa cơ
  chế an toàn dự phòng trong Algorithm 1 (robot dừng khẩn cấp rồi phục hồi mượt).
- **Số vật cản thay đổi theo thời gian** (mô phỏng L_max cố định với padding — vật cản
  xuất hiện/biến mất giữa chừng để kiểm tra cơ chế fixed-size formulation).
- **Vật cản động** (người đi qua) — coi như một "robot ảo" có vận tốc đặt trước, tái
  dùng nguyên cơ chế ràng buộc robot–robot.

Nhắn nếu bạn muốn mình triển khai thêm bất kỳ kịch bản nào ở trên.