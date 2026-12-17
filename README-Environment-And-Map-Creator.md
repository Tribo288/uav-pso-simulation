## Bản đồ JSON và Pygame editor

Bản đồ được lưu trong maps/ dưới dạng JSON. 
File có cấu trúc 
{
  "rows": 10,
  "cols": 10,
  "depot": [x, y],
  "waypoints": [[a, b],....],
  "grid": [
    ....
  ]
}

Tạo bản đồ mới với số hàng/cột đã chọn trước khi mở cửa sổ:

```bash
python map_editor.py --rows <Số> --cols <Số> --name <Tên file> --cell-size <Kích thước(16-50)>
```

Sửa file có sẵn bằng 
```bash
python map_editor.py --load medium.json
```
Trong editor có các công cụ như là
Thêm Waypoint       "W"
Thêm Depot          "E"
Thêm vật cản        "Q"
Xoá ô               "R"
Lưu vào maps/   "Ctrl + S"

Thư viện để đọc bản đồ trong Python:

```python
from environment import GridMap

grid_map = GridMap()
grid_map.load_from_file("maps/<Tên map>.json")
```
## Giới thiệu môi trường environment.py

```
init - khởi tạo các giá trị ban đầu
_validate_state - Kiểm tra hợp lệ toàn bản đồ 
toggle_obstacle - Thêm vật cản
add_waypoint - Thêm waypoint
clear_cell - xoá toàn bộ
get_all_nodes - Lấy các nút depot và waypoint
```

#HotaruYuriw Was Here ^^