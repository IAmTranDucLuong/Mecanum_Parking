# MentorPi M1 đỗ xe bằng imitation learning

[English manual](README.md)

Dự án KIT 3 dùng **Hiwonder MentorPi M1 Mecanum**, demonstration bằng tay cầm và **LeRobot ACT**. Model nhận LiDAR 200 chiều, xuất vận tốc thân xe `[vx, vy, wz]`. Camera RGB được lưu làm bằng chứng nhưng **không phải đầu vào model hiện tại**.

## Phạm vi hiện tại

Thu và đánh giá **6 case ô đỗ bình thường**:

| Thứ tự | Case | Cách thực hiện |
|---|---|---|
| 1 | Tiến — ô phải | Xe chưa đến ô → tiến căn ô → ngang vào → dừng |
| 2 | Lùi — ô phải | Xe đã qua ô → lùi căn ô → ngang vào → dừng |
| 3 | Ngang — ô phải | Xe ngang giữa ô → ngang vào → dừng |
| 4 | Tiến — ô trái | Tương tự bên phải, đổi bên ô |
| 5 | Lùi — ô trái | Tương tự bên phải, đổi bên ô |
| 6 | Ngang — ô trái | Tương tự bên phải, đổi bên ô |

Mục tiêu thu mới: **20 lượt/case, tổng 120**. Thu hết bên phải rồi đổi setup sang trái. **Không có phần hướng dẫn thu ô hẹp**; xoay rồi lùi vào ô hẹp là hướng cải thiện sau.

Thành công đề xuất: toàn bộ xe trong ô, không chạm vật cản, đứng yên ít nhất 3 giây. Cần đo riêng khoảng trống, chiều sâu sử dụng được và bề dày vật cản; không nhầm bề dày hộp với chiều sâu ô.

## Kết quả hiện có và nguồn gốc model

Người vận hành báo robot thật chạy tốt ở các lượt ô thường đã thử, gồm bên trái. **Chưa có số lượt được kiểm đếm để công bố tỷ lệ thành công**. Isaac hiện chỉ là mô phỏng minh họa, còn sai khác với phòng thật.

Checkpoint 18.000 đã thử trước đây được train từ **158 episode có cả nhóm ô hẹp**, chia 110/24/24. Điểm validation 0,4389 không phải tỷ lệ đỗ thành công. Việc đổi phạm vi tài liệu không biến checkpoint cũ thành model chỉ học 6 case. Xem [kết quả và nguồn gốc](docs/RESULTS.md).

Repo không chứa data gần 30 GB, checkpoint, ảnh/mesh/USD robot hoặc workspace ROS của hãng. Giữ bản gốc của bạn; không ghi đè model đang chạy tốt.

## 1. Terminal và môi trường

| Công việc | Nơi thực hiện |
|---|---|
| SSH, mount thẻ, `docker exec`, `docker cp` | Pi bên ngoài Docker, tài khoản `pi` |
| ROS, tay cầm, rosbag | Trong Docker `MentorPi`, tài khoản `ubuntu` |
| Convert/export/train/validation | PC, Conda `lerobot` Python 3.10 |
| ACT inference thật | Worker `.venv-act` trong Docker; ROS dùng Python hệ thống |
| Isaac tùy chọn | Env `env_isaaclab`, tách khỏi `lerobot` |

Nếu terminal tự bật `.venv-sim`, chạy `deactivate` rồi `conda activate lerobot`. Không cần cài lại mỗi khi mở folder. Hướng dẫn cài máy mới nằm trong [README tiếng Anh](README.md#3-pc-installation).

## 2. Vào robot và giới hạn tay cầm

```powershell
ssh pi@192.168.149.1
```

Dùng IP hiện tại nếu khác. Trên Pi:

```bash
docker exec -it -u ubuntu -w /home/ubuntu MentorPi /bin/bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
```

Dừng ACT. Tìm và dừng đúng PID joystick cũ trước khi bật joystick mới. Giữ một terminal chạy:

```bash
export MACHINE_TYPE=MentorPi_Mecanum
ros2 run peripherals joystick_control --ros-args \
  -r __node:=joystick_control \
  -p max_linear:=0.10 -p max_angular:=0.30 \
  -p disable_servo_control:=true
```

Terminal Docker khác đã source ROS: xem `/controller/cmd_vel` khi đẩy hết cần để xác nhận ±0,10 m/s và ±0,30 rad/s. Dữ liệu lịch sử có lệnh lớn hơn giới hạn này; phải ghi nhận sai khác, không tự sửa nhãn để che đi.

## 3. Thẻ dữ liệu và thu episode

Mount thẻ rời vào `/mnt/usb_data` trong Docker theo [hướng dẫn storage](docs/ROBOT_SETUP.md#removable-data-disk). Kiểm tra `df -h /mnt/usb_data` phải ra thẻ khoảng 238 GiB, không phải `overlay 57G`. Không format thẻ hệ điều hành.

Chép `dataset/record_cases.py` vào `/home/ubuntu/mentorpi_parking_project/dataset/`. Trong Docker:

```bash
python3 /home/ubuntu/mentorpi_parking_project/dataset/record_cases.py \
  --output /mnt/usb_data/raw_parking6 --require-mount /mnt/usb_data
```

- Enter bắt đầu → đợi rosbag báo Recording rồi mới lái.
- Đỗ xong, thả tay cầm, đứng yên 3–4 giây → Enter đóng bag.
- Enter giữ lượt thành công; `r` loại và thu lại; `q` thoát tại lời nhắc.
- Đưa xe về vị trí ban đầu sau khi đóng bag. Mỗi lượt ghi cả quá trình đỗ, không chỉ một chuyển động.
- Thêm `--side left` để thu tiếp bên trái. Bộ đếm dựa vào manifest và bag hoàn chỉnh.

Đóng bag không phải lệnh dừng xe. Khi kết thúc, `sync`, thoát Docker và `umount` thẻ trước khi rút. Chép cả collection và manifest sang PC.

## 4. Chuyển dữ liệu và export

PC ở folder gốc repo:

```powershell
conda activate lerobot
python dataset/convert_cases.py D:/collectdata/raw_parking6 data/processed_parking6
python dataset/export_lerobot.py data/processed_parking6 data/lerobot_parking6
```

Để dùng bộ cũ và chỉ lấy 6 case thường:

```powershell
python dataset/convert_cases.py D:/collectdata/raw_cases_160 data/processed_parking6 --allow-failures
```

Xem `failures.json` trước khi chấp nhận bỏ lỗi. Bộ cũ có 2 bag thiếu scan/action; sau khi loại ô hẹp và hai bag này dự kiến còn **118**, chia **82 train / 18 validation / 18 test**. Script in số thực tế. Không dùng số 110/24/24 của model lịch sử cho lần train 6 case mới.

Mã hóa: 100 bin min khoảng cách clip 3 m / 3, nối 100 mask hợp lệ, lấy mẫu 10 Hz theo thời gian nhận bag, giữ command gần nhất. Không đưa NaN thành khoảng cách zero. Chia theo nguyên episode, không trộn frame giữa train và validation.

## 5. Train và chọn checkpoint

```powershell
powershell -ExecutionPolicy Bypass -File scripts/train.ps1
```

Đây là lượt train mới 20.000 bước, batch 16, chunk 10, một action mỗi lần suy luận, checkpoint mỗi 2.000 bước. Wrapper sửa tương thích device của ACT LiDAR-only trong bộ nhớ. Xem [training](docs/TRAINING.md) nếu Windows báo quyền symlink.

```powershell
python training/validate_act.py data/processed_parking6 outputs/act_parking6_001 `
  --exported data/lerobot_parking6 --device cuda --output outputs/validation_parking6
```

Xem sai số từng case, moving/stopped và baseline zero; điểm MAE thấp không chứng minh đỗ thành công. Giữ tập test cho đánh giá cuối sau khi chọn model.

## 6. Nhúng xuống Pi

Giữ môi trường `.venv-act` đã chạy tốt. Chép **toàn bộ** `pretrained_model` vào thư mục model trong Docker, gồm weights và processor JSON. Chép `deployment/mentorpi_act_cases` vào `/home/ubuntu/mentorpi_parking_project/mentorpi_act_cases`.

Trước khi chạy policy, dừng joystick và app đang publish `/controller/cmd_vel`, giữ driver động cơ/LiDAR. Đây chưa phải hệ thống giành quyền tay cầm. Chuẩn bị ngắt nguồn vật lý và khoảng trống.

```bash
bash /home/ubuntu/mentorpi_parking_project/mentorpi_act_cases/run_robot.sh \
  --model /home/ubuntu/mentorpi_parking_project/models/act_018000 --drive
```

`act_018000` là tên model lịch sử đã có trên máy bạn, không được repo cung cấp. Model mới dùng folder riêng và truyền đúng `--model`. Mặc định thử 15 giây, giới hạn từng trục ±0,10 m/s và xoay ±0,30 rad/s. Ctrl+C yêu cầu dừng. Chương trình kiểm tra nguồn lệnh khác, scan/action quá hạn và số bin hợp lệ; không có bộ tránh va chạm đảm bảo an toàn.

Log trong `/home/ubuntu/mentorpi_parking_project/outputs/real_eval/`. Dùng mẫu `evidence/real_trials_template.csv` để ghi từng lượt, layout, checkpoint hash, video và kết quả theo ba tiêu chí. Không tự điền tỷ lệ thành công khi chưa đếm.

## 7. Mô phỏng và cải thiện sau

Xem [phần Isaac](README.md#11-optional-simulation). Hiện mô phỏng động học và LiDAR hình học chưa khớp phòng mở có bàn ghế/người. Vách ngoài được tắt mặc định. Chỉ chỉnh hình học có đo đạc; không ép lệnh để tạo thành công giả.

Ô hẹp còn lỗi chuyển từ xoay sang lùi, đưa vào mục cải thiện sau cùng với goal conditioning, thu transition tốt hơn và hiệu chuẩn mô phỏng. Không đưa nó vào hướng dẫn thu 6 case hiện tại.

[Xem quy trình và bằng chứng báo cáo](docs/DEVELOPMENT_PROCEDURE.md), [khắc phục lỗi](docs/TROUBLESHOOTING.md), [nguồn và bản quyền](THIRD_PARTY_NOTICES.md).
