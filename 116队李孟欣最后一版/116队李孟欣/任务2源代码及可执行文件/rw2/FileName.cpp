#define NOMINMAX
#include <windows.h>
#include <graphics.h>
#include <conio.h>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>
#include <ctime>
#include <iostream>
using namespace std;

// 物理参数（可直接修改）
const double SCALE = 0.03;           // 毫米转像素比例
const double TRACK_WIDTH = 1200 * SCALE;
const double MIN_SAFE_DISTANCE = 5000 * SCALE;  // 最小安全距离（像素）- 2200毫米转换为像素
const double BASE_SAFE_DISTANCE = 5000 * SCALE; // 基础安全距离（像素）- 2200毫米转换为像素
const double MAX_ACCEL = 15.0;         // 固定加速度（像素/秒?）
const double MAX_DECEL = 15.0;         // 固定减速度（像素/秒?）
const double REACTION_TIME = 0.3;      // 反应时间（秒）
const double PORT_WIDTH = 1100 * SCALE;  // 端口宽度（像素）
const double PORT_HEIGHT = 30;         // 端口高度（像素）
const double CAR_LENGTH = 2000 * SCALE;  // 车辆长度（像素）

// 新增：端口停留相关参数
const double PORT_WAIT = 7.5;           // 最大停留时间（秒）
const double PORT_TOLERANCE = 50 * SCALE;  // 端口位置容差（像素）
// 新增：车辆数量选择相关定义
const int MIN_CAR_COUNT = 3;
const int MAX_CAR_COUNT = 7;
const vector<int> VALID_CAR_COUNTS = { 3, 5, 7 };
// 轨道参数
const int STRAIGHT_MM = 40000;
const int RADIUS_MM = 2500;
const double TRACK_LENGTH = 2 * (STRAIGHT_MM + RADIUS_MM * 3.1415926) * SCALE;

// 显示参数
const int WIN_WIDTH = 1800;
const int WIN_HEIGHT = 1000;
const int Y_CENTER = 300 + RADIUS_MM * SCALE;

// 车辆状态
enum CarState {
    MOVING,    // 正常行驶
    APPROACHING, // 接近端口
    WAITING,   // 在端口等待
    DEPARTING  // 离开端口
};

// 车辆结构体
struct ShuttleCar {
    int id;                 // 车辆ID
    double distance;        // 当前行驶距离（像素）
    double speed;           // 当前速度（像素/秒）
    double max_speed;       // 最大允许速度（动态调整）
    bool is_in_curve;       // 是否在弯道区域
    CarState state;         // 当前状态
    int target_port;        // 目标端口编号
    double wait_start_time; // 开始等待的时间
    double wait_duration;   // 需要等待的总时长
    double run_time;       // 累计行驶时间（秒）
    int stop_count;        // 停车次数
    int current_task_id;  // 当前执行的任务ID
    bool has_cargo;         // 新增：是否装载货物
};

// 端口结构体
struct Port {
    int number;             // 端口编号
    double position;        // 在轨道上的位置（像素）
    bool is_upper;          // 是否在上部轨道
    bool is_occupied;       // 是否被占用
    double last_departure_time;  // 上一辆车离开的时间戳
    double cooldown_end_time;    // 停工结束时间（last_departure_time + 停工时间）
};

// 轨道点结构体
struct TrackPoint {
    double x, y;
    double distance;        // 累计距离
};
// 任务类型
enum TaskType {
    LOAD,   // 入库任务（从端口取货）
    UNLOAD  // 出库任务（向端口送货）
};

// 任务结构体
struct Task {
    int id;             // 任务ID
    TaskType type;      // 任务类型
    int source_port;    // 源端口（入库任务）
    int target_port;    // 目标端口（出库任务）
    int assigned_car_id;    // 指定执行车辆ID
    bool completed;     // 任务是否完成
};

// 全局任务队列
vector<Task> task_queue;

// 全局变量
vector<TrackPoint> track_path;       // 预先生成的轨道路径
vector<ShuttleCar> cars;             // 车辆列表
vector<double> carMaxStraightSpeeds; // 每辆车的直道最大速度
vector<Port> ports;                  // 所有端口
double dt = 0.016;                   // 时间步长（秒）
double simulation_time = 0.0;        // 模拟总时间
// 全局变量

// 生成带距离标记的轨道路径
vector<TrackPoint> generateTrack() {
    vector<TrackPoint> path;
    double x0 = 100.0, r = RADIUS_MM * SCALE;
    double x1 = x0 + STRAIGHT_MM * SCALE;
    double y_top = Y_CENTER - r, y_bottom = Y_CENTER + r;
    double dist = 0.0;

    // 上直道
    for (double x = x0; x <= x1; x += 5.0) {
        path.push_back({ x, y_top, dist });
        dist += 5.0;
    }

    // 右半圆
    for (int deg = 180; deg >= 0; deg -= 2) {
        double theta = deg * 3.1415926 / 180.0;  // 替换M_PI
        double x = x1 + r * sin(theta);
        double y = Y_CENTER + r * cos(theta);
        path.push_back({ x, y, dist });
        dist += 2.0 * 3.1415926 * r / 180.0;  // 替换M_PI
    }

    // 下直道
    for (double x = x1; x >= x0; x -= 5.0) {
        path.push_back({ x, y_bottom, dist });
        dist += 5.0;
    }

    // 左半圆
    for (int deg = 180; deg >= 0; deg -= 2) {
        double theta = deg * 3.1415926 / 180.0;  // 替换M_PI
        double x = x0 - r * sin(theta);
        double y = Y_CENTER - r * cos(theta);
        path.push_back({ x, y, dist });
        dist += 2.0 * 3.1415926 * r / 180.0;  // 替换M_PI
    }

    return path;
}
double getCooldownTime(int port_number) {
    // 端口1,3,5,7,9,11停25秒
    if (port_number == 1 || port_number == 3 || port_number == 5 ||
        port_number == 7 || port_number == 9 || port_number == 11) {
        return 25.0; // 25秒
    }

    // 端口16,17,18,13,14,15停30秒
    if (port_number == 16 || port_number == 17 || port_number == 18 ||
        port_number == 13 || port_number == 14 || port_number == 15) {
        return 30.0; // 30秒
    }

    // 端口2,4,6,8,10,12停50秒
    if (port_number == 2 || port_number == 4 || port_number == 6 ||
        port_number == 8 || port_number == 10 || port_number == 12) {
        return 50.0; // 50秒
    }

    // 其他端口默认30秒
    return 30.0;
}
// 初始化端口
void initializePorts() {
    double x = 100 + SCALE * 3250;
    double y = Y_CENTER - (RADIUS_MM + TRACK_WIDTH / 2) * SCALE - PORT_HEIGHT;
    int spacing[] = { 0, 1300, 2500, 1300, 2500, 1300, 2500, 1300, 2500, 1300, 2500, 1300 };

    // 上部端口
    for (int i = 0; i < 12; ++i) {
        int port_number = i + 1;
        double cooldown_time = getCooldownTime(port_number); // 根据端口号获取停工时间

        // 计算端口在轨道上的位置
        double port_x = x + PORT_WIDTH / 2;
        double port_y = Y_CENTER - RADIUS_MM * SCALE;
        double min_dist = DBL_MAX;
        double position = 0.0;

        // 找到轨道上最接近端口中心的点
        for (const auto& point : track_path) {
            double dx = point.x - port_x;
            double dy = point.y - port_y;
            double dist = sqrt(dx * dx + dy * dy);
            if (dist < min_dist) {
                min_dist = dist;
                position = point.distance;
            }
        }

        // 正确初始化端口结构体，包括停工时间
        ports.push_back({
            port_number,
            position,
            true,           // 是否在上部轨道
            false,          // 是否被占用（初始为false）
            0.0,            // 最后离开时间（初始为0）
            0.0             // 停工结束时间（初始为0）
            });

        if (i < 11) x += spacing[i + 1] * SCALE + PORT_WIDTH;
    }

    // 下部端口
    x = 100 + SCALE * 7450;
    y = Y_CENTER + (RADIUS_MM + TRACK_WIDTH / 2) * SCALE;
    spacing[0] = 0; spacing[1] = 1900; spacing[2] = 1900; spacing[3] = 10900; spacing[4] = 1900; spacing[5] = 1900;

    for (int i = 0; i < 6; ++i) {
        int port_number = 18 - i;
        double cooldown_time = getCooldownTime(port_number); // 根据端口号获取停工时间

        // 计算端口在轨道上的位置
        double port_x = x + PORT_WIDTH / 2;
        double port_y = Y_CENTER + RADIUS_MM * SCALE;
        double min_dist = DBL_MAX;
        double position = 0.0;

        // 找到轨道上最接近端口中心的点
        for (const auto& point : track_path) {
            double dx = point.x - port_x;
            double dy = point.y - port_y;
            double dist = sqrt(dx * dx + dy * dy);
            if (dist < min_dist) {
                min_dist = dist;
                position = point.distance;
            }
        }

        // 正确初始化端口结构体，包括停工时间
        ports.push_back({
            port_number,
            position,
            false,          // 是否在上部轨道（下部端口为false）
            false,          // 是否被占用（初始为false）
            0.0,            // 最后离开时间（初始为0）
            0.0             // 停工结束时间（初始为0）
            });

        if (i < 5) x += spacing[i + 1] * SCALE + PORT_WIDTH;
    }
}

// 判断是否在弯道区域
bool isInCurve(double pos) {
    static const double CURVE_START1 = STRAIGHT_MM * SCALE - 200;
    static const double CURVE_END1 = CURVE_START1 + RADIUS_MM * SCALE * 3.1415926 + 200;  // 替换M_PI
    static const double CURVE_START2 = CURVE_END1 + STRAIGHT_MM * SCALE - 200;
    static const double CURVE_END2 = CURVE_START2 + RADIUS_MM * SCALE * 3.1415926 + 200;  // 替换M_PI
    return (pos >= CURVE_START1 && pos < CURVE_END1) || (pos >= CURVE_START2 && pos < CURVE_END2);
}

// 计算动态安全距离（2200毫米基准）
double calculateSafeDistance(double current_speed, double front_speed) {
    // 基础安全距离（2200毫米转换为像素）
    double base_dist = BASE_SAFE_DISTANCE;

    // 反应距离（基于当前速度和反应时间）
    double reaction_dist = current_speed * REACTION_TIME;

    // 制动距离（简化计算）
    double braking_dist = (current_speed > front_speed) ?
        (current_speed - front_speed) * 1.5 : 0;

    // 总安全距离 = 基础距离 + 反应距离 + 制动距离
    return base_dist + reaction_dist + braking_dist;
}

// 寻找前车信息
pair<double, double> findFrontCar(const ShuttleCar& car) {
    double min_dist = INFINITY;
    double front_speed = 0.0;
    for (const auto& other : cars) {
        if (other.id == car.id) continue;
        double delta = other.distance - car.distance;
        if (delta < 0) delta += TRACK_LENGTH;  // 环形轨道处理
        if (delta < min_dist && delta > 0) {
            min_dist = delta;
            front_speed = other.speed;
        }
    }
    return { min_dist, front_speed };
}

// 根据距离查找轨道上的位置
TrackPoint getPositionFromDistance(const vector<TrackPoint>& path, double dist) {
    dist = fmod(dist, TRACK_LENGTH);
    auto it = lower_bound(path.begin(), path.end(), dist,
        [](const TrackPoint& p, double d) { return p.distance < d; });

    if (it == path.end() || it == path.begin()) {
        return path[0];
    }

    // 线性插值以获得更精确的位置
    const TrackPoint& p1 = *(it - 1);
    const TrackPoint& p2 = *it;
    double t = (dist - p1.distance) / (p2.distance - p1.distance);

    return {
        p1.x + t * (p2.x - p1.x),
        p1.y + t * (p2.y - p1.y),
        dist
    };
}


// 获取端口信息
// 返回Port的引用，允许修改原始数据
Port& getPortInfo(int port_number) {
    static Port invalid_port = { -1, 0.0, false, false, 0.0, 0.0 };
    for (auto& port : ports) { // 使用auto&遍历，允许修改
        if (port.number == port_number) {
            return port; // 返回引用
        }
    }
    return invalid_port; // 返回静态无效端口（需谨慎处理）
}
// 添加任务到队列
void addTask(const Task& task) {
    task_queue.push_back(task);
    cout << "任务: " << task.id
        << " 给车辆" << task.assigned_car_id
        << " (类型: " << (task.type == LOAD ? "入库" : "出库")
        << ", 端口: " << task.source_port << " → " << task.target_port << ")" << endl;
}

// 根据ID获取任务
Task getTaskById(int task_id) {
    for (const auto& task : task_queue) {
        if (task.id == task_id) {
            return task;
        }
    }
    return { -1, LOAD, -1, -1, true };  // 默认返回无效任务
}

// 修改setupCarSpeeds函数（简化，无需用户输入）
void setupCarSpeeds() {
    cout << "===== 速度配置 =====" << endl;
    cout << "所有车辆直道最大速度固定为 80 像素/秒" << endl;
    system("pause");
}
// 动态调速核心逻辑（考虑端口停留）
void adjustSpeed(ShuttleCar& car) {
    car.is_in_curve = isInCurve(car.distance);
    // 如果不是等待状态，考虑前车距离
    if (car.state != WAITING) {
        // 寻找前车信息
        auto [front_dist, front_speed] = findFrontCar(car);

        // 计算安全距离
        double safe_dist = calculateSafeDistance(car.speed, front_speed);

        // 紧急制动逻辑
        if (front_dist < safe_dist) {
            car.speed = max(car.speed - MAX_DECEL * dt, 0.0);
            return;
        }
    }
    // 根据车辆ID获取对应的直道最大速度
    double max_straight_speed = carMaxStraightSpeeds[car.id];

    // 计算弯道速度：直道>20则弯道=20，直道≤20则弯道=直道
    double curve_speed = (max_straight_speed > 20.0) ?
        20.0 :
        max_straight_speed;

    // 根据是否在弯道设置目标速度
    double target_speed = car.is_in_curve ?
        curve_speed :         // 弯道速度动态计算
        max_straight_speed;  // 直道速度使用用户配置值

    // 状态机逻辑
    switch (car.state) {
    case MOVING: {
        // 查找分配给自己的未完成任务
        for (auto& task : task_queue) {
            if (task.assigned_car_id == car.id && !task.completed) {
                car.target_port = (task.type == LOAD) ?
                    task.source_port :
                    task.target_port;
                car.current_task_id = task.id;
                car.state = APPROACHING;
                cout << "车辆" << car.id << " 接收任务" << task.id
                    << "，前往端口" << car.target_port << endl;
                break;
            }
        }
        break;
    }


    case APPROACHING: {
        // 找到目标端口
        Port& target_port = getPortInfo(car.target_port);
        if (target_port.number == -1) {
            car.state = MOVING;
            break;
        }

        // 计算到端口的距离
        double delta = target_port.position - car.distance;
        if (delta < 0) delta += TRACK_LENGTH;  // 环形轨道处理

        // 动态计算安全减速距离
        double safe_decel_dist = (car.speed * car.speed) / (2 * MAX_DECEL);
        double reaction_dist = car.speed * REACTION_TIME;
        double total_safe_dist = safe_decel_dist + reaction_dist + 50 * SCALE;

        // 基于剩余距离动态调整目标速度
        if (delta < total_safe_dist) {
            double ideal_speed = sqrt(2 * MAX_DECEL * max(0.0, delta - PORT_TOLERANCE));
            target_speed = min(target_speed, ideal_speed);
        }

        // 如果到达端口附近
        if (delta < PORT_TOLERANCE) {
            car.speed = 0.0;

            // 检查端口是否可用（停工是否结束）
            if (simulation_time >= target_port.cooldown_end_time) {
                // 端口可用，开始等待并占用端口
                car.state = WAITING;
                car.wait_start_time = simulation_time;
                car.wait_duration = PORT_WAIT;
                car.stop_count++;
                target_port.is_occupied = true;
                cout << "车辆" << car.id << " 到达端口" << target_port.number
                    << "，开始等待 " << car.wait_duration << " 秒" << endl;
            }
            else {
                // 端口不可用，进入特殊等待状态（端口停工中）
                car.state = WAITING;
                car.wait_start_time = 0.0;  // 标记为未开始计时
                car.wait_duration = PORT_WAIT;
                cout << "车辆" << car.id << " 到达端口" << target_port.number
                    << "，等待端口停工结束（剩余 "
                    << target_port.cooldown_end_time - simulation_time << " 秒）" << endl;
            }
        }
        break;
    }

    case WAITING: {
        car.speed = 0.0;
        Port& target_port = getPortInfo(car.target_port);

        // 如果是等待端口停工结束
        if (car.wait_start_time == 0.0) {
            if (simulation_time >= target_port.cooldown_end_time) {
                // 端口停工结束，开始计时车辆自身停留
                car.wait_start_time = simulation_time;
                target_port.is_occupied = true;  // 占用端口
                cout << "车辆" << car.id << " 在端口" << target_port.number
                    << " 开始自身停留 " << car.wait_duration << " 秒" << endl;
            }
            else {
                // 继续等待端口停工
                wcout << L"车辆" << car.id << L" 在端口" << target_port.number
                    << L" 等待端口停工结束（剩余 "
                    << target_port.cooldown_end_time - simulation_time << L" 秒）" << endl;
                break;
            }
        }

        // 检查车辆自身停留时间是否结束
        bool car_waiting_done = simulation_time >= car.wait_start_time + car.wait_duration;

        if (car_waiting_done) {
            // 更新任务状态
            for (auto& task : task_queue) {
                if (task.id == car.current_task_id) {
                    task.completed = true;
                    cout << "任务" << task.id << " 已完成" << endl;
                    break;
                }
            }
            // 根据任务类型更新货物状态
            Task task = getTaskById(car.current_task_id);
            if (task.type == LOAD) {
                car.has_cargo = true;  // 装载任务完成后，车辆有货物
            }
            else if (task.type == UNLOAD) {
                car.has_cargo = false; // 卸载任务完成后，车辆无货物
            }
            car.state = DEPARTING;

            // 更新端口的停工时间
            target_port.last_departure_time = simulation_time;
            target_port.cooldown_end_time = simulation_time + getCooldownTime(car.target_port);
            cout << "车辆" << car.id << " 离开端口" << target_port.number
                << "，端口将停工至 " << target_port.cooldown_end_time << "s" << endl;
        }
        else {
            // 显示剩余自身停留时间
            wcout << L"车辆" << car.id << L" 在端口" << target_port.number
                << L" 自身停留中（剩余 "
                << car.wait_start_time + car.wait_duration - simulation_time << L" 秒）" << endl;
        }
        break;
    }

    case DEPARTING: {


        // 离开端口，标记端口为未占用
        Port& target_port = getPortInfo(car.target_port); // 获取引用！
        if (target_port.number != -1) {
            target_port.is_occupied = false;
            cout << "车辆" << car.id << " 释放端口" << target_port.number << endl;
        }
        // 缓慢加速，然后恢复正常行驶
        target_speed = min(target_speed, (simulation_time - car.wait_start_time - car.wait_duration) * 10);

        // 离开端口一定距离后，恢复正常行驶
        double delta = car.distance - target_port.position;
        if (delta < 0) delta += TRACK_LENGTH;  // 环形轨道处理

        if (delta > 500 * SCALE) {
            car.state = MOVING;
        }
        break;
    }
    }



    // 正常加减速（统一加速度）
    double speed_diff = target_speed - car.speed;
    if (abs(speed_diff) < MAX_ACCEL * dt) {
        car.speed = target_speed;  // 小调整直接到位
    }
    else if (speed_diff > 0) {
        car.speed += MAX_ACCEL * dt;  // 加速
    }
    else {
        car.speed -= MAX_ACCEL * dt;  // 减速
    }
}

// 绘制轨道
void drawTrack() {
    setlinecolor(BLACK);
    setlinestyle(PS_SOLID, 2);  // 使用setlinestyle替代setlinewidth

    // 绘制轨道轮廓
    for (size_t i = 0; i < track_path.size() - 1; i++) {
        line(track_path[i].x, track_path[i].y, track_path[i + 1].x, track_path[i + 1].y);
    }

    // 绘制轨道边界
    setlinecolor(DARKGRAY);
    double inner_width = TRACK_WIDTH / 2;
    double outer_width = TRACK_WIDTH / 2;

    for (size_t i = 0; i < track_path.size() - 1; i++) {
        double dx = track_path[i + 1].x - track_path[i].x;
        double dy = track_path[i + 1].y - track_path[i].y;
        double len = sqrt(dx * dx + dy * dy);

        if (len > 0) {
            double nx = -dy / len;  // 法向量 x
            double ny = dx / len;   // 法向量 y

            // 内边界
            double x1 = track_path[i].x + nx * inner_width;
            double y1 = track_path[i].y + ny * inner_width;
            double x2 = track_path[i + 1].x + nx * inner_width;
            double y2 = track_path[i + 1].y + ny * inner_width;
            line(x1, y1, x2, y2);

            // 外边界
            x1 = track_path[i].x - nx * outer_width;
            y1 = track_path[i].y - ny * outer_width;
            x2 = track_path[i + 1].x - nx * outer_width;
            y2 = track_path[i + 1].y - ny * outer_width;
            line(x1, y1, x2, y2);
        }
    }
}

// 绘制端口
void drawPort(int x, int y, bool isUpper, int number, bool is_occupied) {
    // 获取端口信息（用于检查停工状态）
    Port& port = getPortInfo(number);
    bool is_cooldown = (simulation_time < port.cooldown_end_time);

    // 根据状态设置填充颜色
    COLORREF fill_color;
    if (is_occupied) {
        fill_color = RGB(255, 100, 100); // 红色：车辆占用中
    }
    else if (is_cooldown) {
        fill_color = RGB(100, 100, 255); // 蓝色：停工中
    }
    else {
        fill_color = LIGHTGRAY;           // 灰色：空闲
    }
    setfillcolor(fill_color);
    fillrectangle(x, y, x + PORT_WIDTH, y + PORT_HEIGHT);

    // 绘制端口编号
    setbkmode(TRANSPARENT);
    settextcolor(BLACK);
    settextstyle(16, 0, _T("SimHei"));
    wstring label = to_wstring(number);
    int text_width = textwidth(label.c_str());
    int text_x = x + (PORT_WIDTH - text_width) / 2;

    if (isUpper) {
        outtextxy(text_x, y - 25, label.c_str());  // 上方区域：数字在上
    }
    else {
        outtextxy(text_x, y + PORT_HEIGHT + 5, label.c_str());  // 下方区域：数字在下
    }

    // 绘制箭头（入库/出库方向）
    bool arrowUp = false;
    if (isUpper) {
        arrowUp = (number % 2 == 1);  // 上方奇数端口为入库
    }
    else {
        arrowUp = (number >= 16 && number <= 18);  // 下方16-18号为入库
    }

    int arrow_x = x + PORT_WIDTH / 2;
    int arrow_y = y + PORT_HEIGHT / 2;

    if (arrowUp) {
        // 向上箭头
        line(arrow_x, arrow_y + 5, arrow_x, arrow_y - 5);
        line(arrow_x, arrow_y - 5, arrow_x - 4, arrow_y - 1);
        line(arrow_x, arrow_y - 5, arrow_x + 4, arrow_y - 1);
    }
    else {
        // 向下箭头
        line(arrow_x, arrow_y - 5, arrow_x, arrow_y + 5);
        line(arrow_x, arrow_y + 5, arrow_x - 4, arrow_y + 1);
        line(arrow_x, arrow_y + 5, arrow_x + 4, arrow_y + 1);
    }
}

// 绘制上方端口
void drawUpperPorts() {
    double x = 100 + SCALE * 3250;
    double y = Y_CENTER - (RADIUS_MM + TRACK_WIDTH / 2) * SCALE - PORT_HEIGHT - 20;
    int spacing[] = { 0, 1300, 2500, 1300, 2500, 1300, 2500, 1300, 2500, 1300, 2500, 1300 };

    for (int i = 0; i < 12; ++i) {
        Port& port = getPortInfo(i + 1); // 使用getPortInfo获取引用
        drawPort(x, y, true, i + 1, port.is_occupied);
        if (i < 11) x += spacing[i + 1] * SCALE + PORT_WIDTH;
    }
}

// 绘制下方端口
void drawLowerPorts() {
    double x = 100 + SCALE * 7450;
    double y = Y_CENTER + (RADIUS_MM + TRACK_WIDTH / 2) * SCALE + 20;
    int spacing[] = { 0, 1900, 1900, 10900, 1900, 1900 };

    for (int i = 0; i < 6; ++i) {
        Port& port = getPortInfo(18 - i); // 使用getPortInfo获取引用
        drawPort(x, y, false, 18 - i, port.is_occupied);
        if (i < 5) x += spacing[i + 1] * SCALE + PORT_WIDTH;
    }
}

// 绘制车辆
void drawCar(const ShuttleCar& car) {
    // 查找车辆在轨道上的位置
    TrackPoint pos = getPositionFromDistance(track_path, car.distance);

    // 计算车辆朝向（轨道切线方向）
    TrackPoint next_pos = getPositionFromDistance(track_path, car.distance + 10);
    double dx = next_pos.x - pos.x;
    double dy = next_pos.y - pos.y;
    double len = sqrt(dx * dx + dy * dy);

    if (len > 0) {
        dx /= len;
        dy /= len;
    }

    // 计算垂直于轨道的方向
    double nx = -dy;
    double ny = dx;

    // 根据状态设置车辆颜色
    COLORREF car_color;
    switch (car.state) {
    case MOVING:
        car_color = car.is_in_curve ? RGB(255, 100, 100) : RGB(100, 100, 255);
        break;
    case APPROACHING:
        car_color = RGB(255, 165, 0);  // 橙色
        break;
    case WAITING:
        car_color = RGB(255, 0, 0);    // 红色
        break;
    case DEPARTING:
        car_color = RGB(0, 255, 0);    // 绿色
        break;
    default:
        car_color = BLACK;
    }

    // 安全状态判断
    if (car.state == MOVING) {
        auto [front_dist, _] = findFrontCar(car);
        if (front_dist < MIN_SAFE_DISTANCE * 1.2) {
            car_color = RGB(255, 200, 0);  // 接近安全距离，黄色
        }
        if (front_dist < MIN_SAFE_DISTANCE) {
            car_color = RGB(255, 0, 0);    // 低于安全距离，红色
        }
    }

    setfillcolor(car_color);

    // 计算四个顶点
    POINT pts[4] = {
        { (int)(pos.x - dx * CAR_LENGTH / 2 - nx * 15), (int)(pos.y - dy * CAR_LENGTH / 2 - ny * 15) },
        { (int)(pos.x + dx * CAR_LENGTH / 2 - nx * 15), (int)(pos.y + dy * CAR_LENGTH / 2 - ny * 15) },
        { (int)(pos.x + dx * CAR_LENGTH / 2 + nx * 15), (int)(pos.y + dy * CAR_LENGTH / 2 + ny * 15) },
        { (int)(pos.x - dx * CAR_LENGTH / 2 + nx * 15), (int)(pos.y - dy * CAR_LENGTH / 2 + ny * 15) }
    };

    fillpolygon(pts, 4);

    // 显示车辆信息
    settextcolor(BLACK);
    settextstyle(16, 0, _T("SimHei"));
    wstring info = L"ID:" + to_wstring(car.id) + L" V:" +
        to_wstring((int)car.speed) + L"px/s [";

    switch (car.state) {
    case MOVING:
        info += L"行驶";
        break;
    case APPROACHING:
        info += L"接近端口" + to_wstring(car.target_port);
        break;
    case WAITING:
        info += L"等待 " + to_wstring((double)(car.wait_duration - (simulation_time - car.wait_start_time))) + L"s";
        break;
    case DEPARTING:
        info += L"离开";
        break;
    default:
        info += L"未知";
    }

    info += L"]";
    outtextxy(pos.x - 60, pos.y - 40, info.c_str());
    if (car.has_cargo) {
        settextcolor(YELLOW);
        settextstyle(24, 0, _T("SimHei"));
        outtextxy(pos.x - 12, pos.y - 12, L"有");
    }
    // 绘制安全距离指示线（调试用）
    if (car.state == MOVING) {
        setlinecolor(GREEN);
        double safe_dist = calculateSafeDistance(car.speed, 0);
        TrackPoint safe_pos = getPositionFromDistance(track_path, car.distance + safe_dist);
        line(pos.x, pos.y, safe_pos.x, safe_pos.y);

        // 绘制实际距离指示线
        auto [front_dist, front_speed] = findFrontCar(car);
        if (front_dist < TRACK_LENGTH / 2) {  // 只显示较近的车辆
            setlinecolor(BLUE);
            TrackPoint front_pos = getPositionFromDistance(track_path, car.distance + front_dist);
            line(pos.x, pos.y, front_pos.x, front_pos.y);

            // 显示实际距离（毫米单位，减去2000毫米）
            int displayed_dist = (int)(front_dist / SCALE) - 2000;
            wstring dist_text = L"D:" + to_wstring(max(0, displayed_dist)) + L"mm";
            int mid_x = (pos.x + front_pos.x) / 2;
            int mid_y = (pos.y + front_pos.y) / 2;
            outtextxy(mid_x, mid_y - 20, dist_text.c_str());
        }
    }
}
void drawMonitor() {
    setbkmode(TRANSPARENT);
    settextcolor(BLACK);

    // 轨道上方的整合信息面板
    int panel_height = 160;

    // 创建一个半透明背景区域
    setfillcolor(RGB(240, 240, 240));
    setlinecolor(BLACK);
    fillrectangle(10, 10, WIN_WIDTH - 10, 10 + panel_height);

    // 标题
    settextstyle(18, 0, _T("SimHei"));
    outtextxy(20, 15, L"穿梭车轨道监控系统");

    // 仿真时间和倍速控制（向左移动，与标题保持间距）
    int hours = (int)simulation_time / 3600;
    int minutes = ((int)simulation_time % 3600) / 60;
    int seconds = (int)simulation_time % 60;
    wchar_t time_str[40];
    swprintf_s(time_str, L"仿真时间: %02d:%02d:%02d", hours, minutes, seconds);

    settextstyle(14, 0, _T("SimHei"));
    int text_width = textwidth(time_str);
    int title_width = textwidth(L"穿梭车轨道监控系统");
    int left_margin = 30;  // 与标题的间距

    // 计算左侧起始位置
    int start_x = 25 + title_width + left_margin;
    outtextxy(start_x, 25, time_str);

    // 分隔线（延伸到时间显示下方）
    setlinecolor(DARKGRAY);
    line(20, 50, WIN_WIDTH - 20, 50);

    // 车辆信息（显示前3辆车）
    settextstyle(14, 0, _T("SimHei"));
    for (int i = 0; i < cars.size(); i++) {
        const auto& car = cars[i];
        auto [front_dist, front_speed] = findFrontCar(car);

        wstring status;
        switch (car.state) {
        case MOVING: status = L"行驶中"; break;
        case APPROACHING: status = L"前往端口" + to_wstring(car.target_port); break;
        case WAITING: status = L"等待中 " + to_wstring((int)(car.wait_duration - (simulation_time - car.wait_start_time))) + L"s"; break;
        case DEPARTING: status = L"离开端口"; break;
        default: status = L"未知状态";
        }
        // 计算行驶时间（小时:分钟:秒）
        int run_hours = (int)car.run_time / 3600;
        int run_minutes = ((int)car.run_time % 3600) / 60;
        int run_seconds = (int)car.run_time % 60;

        // 格式化时间字符串
        wchar_t time_str[100];
        swprintf_s(time_str, L"行驶时间: %02d:%02d:%02d", run_hours, run_minutes, run_seconds);

        // 添加停车次数
        wstring stop_info = L" 停车次数: " + to_wstring(car.stop_count);

        // 合并信息文本
        wstring info_text = L"车辆" + to_wstring(car.id) + L": " +
            to_wstring((int)car.speed) + L"px/s [" + status + L"] " +
            time_str + stop_info; // 整合时间和停车次数
        outtextxy(20, 60 + i * 30, info_text.c_str());

        int displayed_dist = (int)(front_dist / SCALE) - 2000;
        wstring dist_text = L"前车距离: " + to_wstring(max(0, displayed_dist)) + L"mm";

        double target_speed = car.is_in_curve ?
            ((car.max_speed > 20.0) ? 20.0 : car.max_speed) :
            car.max_speed;
        wstring target_text = L"目标速度: " + to_wstring((int)target_speed) + L"px/s";

        COLORREF dist_color = (front_dist >= MIN_SAFE_DISTANCE) ? GREEN : RED;
        settextcolor(dist_color);
        outtextxy(900, 60 + i * 30, dist_text.c_str());
        settextcolor(BLACK);
        outtextxy(550, 60 + i * 30, target_text.c_str());
    }

    // 底部：安全状态和物理参数
    bool all_safe = true;
    for (const auto& car : cars) {
        auto [front_dist, _] = findFrontCar(car);
        if (front_dist < MIN_SAFE_DISTANCE && car.state == MOVING) {
            all_safe = false;
            break;
        }
    }
    // 显示任务队列
    settextcolor(BLACK);
    outtextxy(20, 480, L"车辆-任务分配:");
    for (int i = 0; i < cars.size(); i++) {
        const auto& car = cars[i];
        wstring task_info = L"车辆" + to_wstring(car.id) + L": ";

        if (car.current_task_id != -1) {
            // 查找当前任务
            for (const auto& task : task_queue) {
                if (task.id == car.current_task_id) {
                    task_info += L"任务" + to_wstring(task.id) + L" (" +
                        (task.type == LOAD ? L"入库" : L"出库") + L")";
                    break;
                }
            }
        }
        else {
            task_info += L"空闲";
        }

        outtextxy(40, 500 + i * 20, task_info.c_str());
    }

    wstring safety_status = all_safe ? L"安全状态: 正常" : L"安全状态: 警告";
    wstring param_text = L"加速度: " + to_wstring(MAX_ACCEL) + L"px/s?  减速度: " +
        to_wstring(MAX_DECEL) + L"px/s?  基础安全距离: " +
        to_wstring((int)(BASE_SAFE_DISTANCE / SCALE)) + L"mm";

    wstring bottom_text = safety_status + L"   " + param_text;
    settextcolor(all_safe ? GREEN : RED);
    outtextxy(20, panel_height - 15, bottom_text.c_str());
    settextcolor(BLACK);
}
// 初始化车辆（修正版）
void initializeCars(int carCount) {
    srand(static_cast<unsigned int>(time(nullptr)));
    cars.clear();
    cars.resize(carCount);
    // 动态调整速度数组大小
    carMaxStraightSpeeds.resize(carCount);
    for (int i = 0; i < carCount; i++) {
        carMaxStraightSpeeds[i] = 80.0; // 固定为80
    }

    // 查找15号端口位置
    double start_position = 0.0;
    bool found = false;
    for (const auto& port : ports) {
        if (port.number == 15) {
            start_position = port.position;
            found = true;
            std::wcout << L"找到15号端口，位置: " << start_position << L"px" << std::endl;
            break;
        }
    }

    if (!found) {
        std::wcout << L"错误：未找到15号端口！使用轨道起点作为默认位置。" << std::endl;
        start_position = 0.0;
    }

    // 车辆间距（毫米）
    const double spacing_mm = 2200;
    const double spacing_px = spacing_mm * SCALE;


    for (int i = 0; i < carCount; i++) {
        // 计算车辆位置（使用更精确的环形轨道处理）
        double position = start_position - i * spacing_px;
        while (position >= TRACK_LENGTH) position -= TRACK_LENGTH;
        while (position < 0) position += TRACK_LENGTH;

        // 验证位置是否在轨道上
        TrackPoint pos_info = getPositionFromDistance(track_path, position);
        std::wcout << L"车辆" << i << L" 目标位置: " << position
            << L"px, 实际轨道坐标: (" << pos_info.x << ", " << pos_info.y << ")" << std::endl;

        // 生成0.7-1.0之间的随机因子
        double random_factor = 0.7 + (rand() / (double)RAND_MAX) * 0.3;
        cars[i] = {
            i,                          // ID
            position,                   // 从15号端口开始，每隔2200毫米
           0.0, // 使用用户配置的速度
            carMaxStraightSpeeds[i],    // 最大速度
            isInCurve(position),        // 初始是否在弯道
            MOVING,                     // 初始状态
            -1,                         // 无目标端口
            0.0,                        // 等待开始时间
            0.0  ,                       // 等待持续时间
            0.0 ,            // run_time 初始为0
            0 ,                      // stop_count 初始为0
            -1,
            false
        };
    }
}

// 主模拟函数
void simulate(int carCount) {
    initgraph(WIN_WIDTH, WIN_HEIGHT);
    setbkcolor(WHITE);
    cleardevice();

    // 生成轨道路径
    track_path = generateTrack();

    // 初始化端口
    initializePorts();



    // 初始化车辆
    initializeCars(carCount);




    DWORD last_time = GetTickCount();
    BeginBatchDraw();

    while (!_kbhit()) {


        // 计算时间步长
        DWORD current_time = GetTickCount();
        dt = (current_time - last_time) / 1000.0; // 固定时间步长
        dt = min(dt, 0.05);
        last_time = current_time;
        simulation_time += dt;

        cleardevice();

        // 绘制轨道和端口
        drawTrack();
        drawUpperPorts();
        drawLowerPorts();

        // 绘制所有车辆
        for (auto& car : cars) {
            drawCar(car);
        }

        // 更新车辆状态
        for (auto& car : cars) {
            adjustSpeed(car);
            if (car.state != WAITING) {  // 等待状态不移动
                car.distance += car.speed * dt;
                car.run_time += dt; // elapsed是时间步长
                if (car.distance >= TRACK_LENGTH) car.distance -= TRACK_LENGTH;
            }
        }

        // 绘制监控面板
        drawMonitor();

        FlushBatchDraw();
        Sleep(16);
    }

    EndBatchDraw();
    closegraph();
}

int main() {
    setupCarSpeeds();

    // ================== 车辆数量选择（移至main函数） ==================
    int carCount = 3; // 默认3辆
    cout << "===== 选择车辆数量 =====" << endl;
    cout << "请输入车辆数量（3/5/7）: ";
    cin >> carCount;

    // 验证输入有效性
    while (find(VALID_CAR_COUNTS.begin(), VALID_CAR_COUNTS.end(), carCount) == VALID_CAR_COUNTS.end()) {
        cout << "输入无效，请重新输入（3/5/7）: ";
        cin >> carCount;
    }
    cout << "已选择 " << carCount << " 辆穿梭车" << endl;
    // ================== 结束选择 ==================

    // ================== 动态添加任务（根据车辆数量） ==================
    if (carCount == 3) {
        // 任务1-18：从端口16到1,3,5,7,9,11循环

        addTask({ 1, LOAD, 16, 0, 2, false });
        addTask({ 1001, UNLOAD, 0, 1, 2, false });
        addTask({ 2, LOAD, 16, 0, 2, false });
        addTask({ 1002, UNLOAD, 0, 3, 2, false });
        addTask({ 3, LOAD, 16, 0, 2, false });
        addTask({ 1003, UNLOAD, 0, 5, 2, false });
        addTask({ 4, LOAD, 16, 0, 2, false });
        addTask({ 1004, UNLOAD, 0, 7, 2, false });
        addTask({ 5, LOAD, 16, 0, 2, false });
        addTask({ 1005, UNLOAD, 0, 9, 2, false });
        addTask({ 6, LOAD, 16, 0, 2, false });
        addTask({ 1006, UNLOAD, 0, 11, 2, false });
        addTask({ 7, LOAD, 16, 0, 2, false });
        addTask({ 1007, UNLOAD, 0, 1, 2, false });
        addTask({ 8, LOAD, 16, 0, 2, false });
        addTask({ 1008, UNLOAD, 0, 3, 2, false });
        addTask({ 9, LOAD, 16, 0, 2, false });
        addTask({ 1009, UNLOAD, 0, 5, 2, false });
        addTask({ 10, LOAD, 16, 0, 2, false });
        addTask({ 1010, UNLOAD, 0, 7, 2, false });
        addTask({ 11, LOAD, 16, 0, 2, false });
        addTask({ 1011, UNLOAD, 0, 9, 2, false });
        addTask({ 12, LOAD, 16, 0, 2, false });
        addTask({ 1012, UNLOAD, 0, 11, 2, false });
        addTask({ 13, LOAD, 16, 0, 2, false });
        addTask({ 1013, UNLOAD, 0, 1, 2, false });
        addTask({ 14, LOAD, 16, 0, 2, false });
        addTask({ 1014, UNLOAD, 0, 3, 2, false });
        addTask({ 15, LOAD, 16, 0, 2, false });
        addTask({ 1015, UNLOAD, 0, 5, 2, false });
        addTask({ 16, LOAD, 16, 0, 2, false });
        addTask({ 1016, UNLOAD, 0, 7, 2, false });
        addTask({ 17, LOAD, 16, 0, 2, false });
        addTask({ 1017, UNLOAD, 0, 9, 2, false });
        addTask({ 18, LOAD, 16, 0, 2, false });
        addTask({ 1018, UNLOAD, 0, 11, 2, false });
        // 任务73-81：从端口6出发（目标端口按顺序13-15循环3次）
        addTask({ 73, LOAD, 6, 0, 1, false });
        addTask({ 1073, UNLOAD, 0, 13, 1, false });
        addTask({ 74, LOAD, 6, 0, 1, false });
        addTask({ 1074, UNLOAD, 0, 14, 1, false });
        addTask({ 75, LOAD, 6, 0, 1, false });
        addTask({ 1075, UNLOAD, 0, 15, 1, false });
        addTask({ 76, LOAD, 6, 0, 1, false });
        addTask({ 1076, UNLOAD, 0, 13, 1, false });
        addTask({ 77, LOAD, 6, 0, 1, false });
        addTask({ 1077, UNLOAD, 0, 14, 1, false });
        addTask({ 78, LOAD, 6, 0, 1, false });
        addTask({ 1078, UNLOAD, 0, 15, 1, false });
        addTask({ 79, LOAD, 6, 0, 1, false });
        addTask({ 1079, UNLOAD, 0, 13, 1, false });
        addTask({ 80, LOAD, 6, 0, 1, false });
        addTask({ 1080, UNLOAD, 0, 14, 1, false });
        addTask({ 81, LOAD, 6, 0, 1, false });
        addTask({ 1081, UNLOAD, 0, 15, 1, false });


        // 任务82-90：从端口8出发（目标端口按顺序13-15循环3次）
        addTask({ 82, LOAD, 8, 0, 1, false });
        addTask({ 1082, UNLOAD, 0, 13, 1, false });
        addTask({ 83, LOAD, 8, 0, 1, false });
        addTask({ 1083, UNLOAD, 0, 14, 1, false });
        addTask({ 84, LOAD, 8, 0, 1, false });
        addTask({ 1084, UNLOAD, 0, 15, 1, false });
        addTask({ 85, LOAD, 8, 0, 1, false });
        addTask({ 1085, UNLOAD, 0, 13, 1, false });
        addTask({ 86, LOAD, 8, 0, 1, false });
        addTask({ 1086, UNLOAD, 0, 14, 1, false });
        addTask({ 87, LOAD, 8, 0, 1, false });
        addTask({ 1087, UNLOAD, 0, 15, 1, false });
        addTask({ 88, LOAD, 8, 0, 1, false });
        addTask({ 1088, UNLOAD, 0, 13, 1, false });
        addTask({ 89, LOAD, 8, 0, 1, false });
        addTask({ 1089, UNLOAD, 0, 14, 1, false });
        addTask({ 90, LOAD, 8, 0, 1, false });
        addTask({ 1090, UNLOAD, 0, 15, 1, false });
        // 任务19-36：从端口17出发（目标端口按顺序1-18）
        addTask({ 19, LOAD, 17, 0, 1, false });
        addTask({ 1019, UNLOAD, 0, 1, 1, false });
        addTask({ 20, LOAD, 17, 0, 1, false });
        addTask({ 1020, UNLOAD, 0, 3, 1, false });
        addTask({ 21, LOAD, 17, 0, 1, false });
        addTask({ 1021, UNLOAD, 0, 5, 1, false });
        addTask({ 22, LOAD, 17, 0, 1, false });
        addTask({ 1022, UNLOAD, 0, 7, 1, false });
        addTask({ 23, LOAD, 17, 0, 1, false });
        addTask({ 1023, UNLOAD, 0, 9, 1, false });
        addTask({ 24, LOAD, 17, 0, 1, false });
        addTask({ 1024, UNLOAD, 0, 11, 1, false });
        addTask({ 25, LOAD, 17, 0, 1, false });
        addTask({ 1025, UNLOAD, 0, 1, 1, false });
        addTask({ 26, LOAD, 17, 0, 1, false });
        addTask({ 1026, UNLOAD, 0, 3, 1, false });
        addTask({ 27, LOAD, 17, 0, 1, false });
        addTask({ 1027, UNLOAD, 0, 5, 1, false });
        addTask({ 28, LOAD, 17, 0, 1, false });
        addTask({ 1028, UNLOAD, 0, 7, 1, false });
        addTask({ 29, LOAD, 17, 0, 1, false });
        addTask({ 1029, UNLOAD, 0, 9, 1, false });
        addTask({ 30, LOAD, 17, 0, 1, false });
        addTask({ 1030, UNLOAD, 0, 11, 1, false });
        addTask({ 31, LOAD, 17, 0, 1, false });
        addTask({ 1031, UNLOAD, 0, 1, 1, false });
        addTask({ 32, LOAD, 17, 0, 1, false });
        addTask({ 1032, UNLOAD, 0, 3, 1, false });
        addTask({ 33, LOAD, 17, 0, 1, false });
        addTask({ 1033, UNLOAD, 0, 5, 1, false });
        addTask({ 34, LOAD, 17, 0, 1, false });
        addTask({ 1034, UNLOAD, 0, 7, 1, false });
        addTask({ 35, LOAD, 17, 0, 1, false });
        addTask({ 1035, UNLOAD, 0, 9, 1, false });
        addTask({ 36, LOAD, 17, 0, 1, false });
        addTask({ 1036, UNLOAD, 0, 11, 1, false });

        // 任务37-54：从端口18出发（目标端口按顺序1-18）
        addTask({ 37, LOAD, 18, 0, 0, false });
        addTask({ 1037, UNLOAD, 0, 1, 0, false });
        addTask({ 38, LOAD, 18, 0, 0, false });
        addTask({ 1038, UNLOAD, 0, 3, 0, false });
        addTask({ 39, LOAD, 18, 0, 0,false });
        addTask({ 1039, UNLOAD, 0, 5, 0, false });
        addTask({ 40, LOAD, 18, 0, 0, false });
        addTask({ 1040, UNLOAD, 0, 7, 0, false });
        addTask({ 41, LOAD, 18, 0, 0, false });
        addTask({ 1041, UNLOAD, 0, 9, 0, false });
        addTask({ 42, LOAD, 18, 0, 0, false });
        addTask({ 1042, UNLOAD, 0, 11, 0, false });
        addTask({ 43, LOAD, 18, 0, 0, false });
        addTask({ 1043, UNLOAD, 0, 1, 0, false });
        addTask({ 44, LOAD, 18, 0, 0, false });
        addTask({ 1044, UNLOAD, 0, 3, 0, false });
        addTask({ 45, LOAD, 18, 0, 0, false });
        addTask({ 1045, UNLOAD, 0, 5, 0, false });
        addTask({ 46, LOAD, 18, 0, 0, false });
        addTask({ 1046, UNLOAD, 0, 7, 0, false });
        addTask({ 47, LOAD, 18, 0, 0, false });
        addTask({ 1047, UNLOAD, 0, 9, 0, false });
        addTask({ 48, LOAD, 18, 0, 0, false });
        addTask({ 1048, UNLOAD, 0, 11, 0, false });
        addTask({ 49, LOAD, 18, 0, 0, false });
        addTask({ 1049, UNLOAD, 0, 1, 0, false });
        addTask({ 50, LOAD, 18, 0, 0, false });
        addTask({ 1050, UNLOAD, 0, 3, 0, false });
        addTask({ 51, LOAD, 18, 0, 0, false });
        addTask({ 1051, UNLOAD, 0, 5, 0, false });
        addTask({ 52, LOAD, 18, 0, 0, false });
        addTask({ 1052, UNLOAD, 0, 7, 0, false });
        addTask({ 53, LOAD, 18, 0, 0, false });
        addTask({ 1053, UNLOAD, 0, 9, 0, false });
        addTask({ 54, LOAD, 18, 0, 0, false });
        addTask({ 1054, UNLOAD, 0, 11, 0, false });

        addTask({ 55, LOAD, 2, 0, 2, false });
        addTask({ 1055, UNLOAD, 0, 13, 2, false });
        addTask({ 56, LOAD, 2, 0, 2, false });
        addTask({ 1056, UNLOAD, 0, 14, 2, false });
        addTask({ 57, LOAD, 2, 0, 2, false });
        addTask({ 1057, UNLOAD, 0, 15, 2, false });
        addTask({ 58, LOAD, 2, 0, 2, false });
        addTask({ 1058, UNLOAD, 0, 13, 2, false });
        addTask({ 59, LOAD, 2, 0, 2, false });
        addTask({ 1059, UNLOAD, 0, 14, 2, false });
        addTask({ 60, LOAD, 2, 0, 2, false });
        addTask({ 1060, UNLOAD, 0, 15, 2, false });
        addTask({ 61, LOAD, 2, 0, 2, false });
        addTask({ 1061, UNLOAD, 0, 13, 2, false });
        addTask({ 62, LOAD, 2, 0, 2, false });
        addTask({ 1062, UNLOAD, 0, 14, 2, false });
        addTask({ 63, LOAD, 2, 0, 2, false });
        addTask({ 1063, UNLOAD, 0, 15, 2, false });


        // 任务64-72：从端口4出发（目标端口按顺序13-15循环3次）
        addTask({ 64, LOAD, 4, 0, 2, false });
        addTask({ 1064, UNLOAD, 0, 13, 2, false });
        addTask({ 65, LOAD, 4, 0, 2, false });
        addTask({ 1065, UNLOAD, 0, 14, 2, false });
        addTask({ 66, LOAD, 4, 0, 2, false });
        addTask({ 1066, UNLOAD, 0, 15, 2, false });
        addTask({ 67, LOAD, 4, 0, 2, false });
        addTask({ 1067, UNLOAD, 0, 13, 2, false });
        addTask({ 68, LOAD, 4, 0, 2, false });
        addTask({ 1068, UNLOAD, 0, 14, 2, false });
        addTask({ 69, LOAD, 4, 0, 2, false });
        addTask({ 1069, UNLOAD, 0, 15, 2, false });
        addTask({ 70, LOAD, 4, 0, 2, false });
        addTask({ 1070, UNLOAD, 0, 13, 2, false });
        addTask({ 71, LOAD, 4, 0, 2, false });
        addTask({ 1071, UNLOAD, 0, 14, 2, false });
        addTask({ 72, LOAD, 4, 0, 2, false });
        addTask({ 1072, UNLOAD, 0, 15, 2, false });





        // 任务91-99：从端口10出发（目标端口按顺序13-15循环3次）
        addTask({ 91, LOAD, 10, 0, 0, false });
        addTask({ 1091, UNLOAD, 0, 13, 0, false });
        addTask({ 92, LOAD, 10, 0, 0, false });
        addTask({ 1092, UNLOAD, 0, 14, 0, false });
        addTask({ 93, LOAD, 10, 0, 0, false });
        addTask({ 1093, UNLOAD, 0, 15, 0, false });
        addTask({ 94, LOAD, 10, 0, 0, false });
        addTask({ 1094, UNLOAD, 0, 13, 0, false });
        addTask({ 95, LOAD, 10, 0, 0, false });
        addTask({ 1095, UNLOAD, 0, 14, 0, false });
        addTask({ 96, LOAD, 10, 0, 0, false });
        addTask({ 1096, UNLOAD, 0, 15, 0, false });
        addTask({ 97, LOAD, 10, 0, 0, false });
        addTask({ 1097, UNLOAD, 0, 13, 0, false });
        addTask({ 98, LOAD, 10, 0, 0, false });
        addTask({ 1098, UNLOAD, 0, 14, 0, false });
        addTask({ 99, LOAD, 10, 0, 0, false });
        addTask({ 1099, UNLOAD, 0, 15, 0, false });

        // 任务100-108：从端口12出发（目标端口按顺序13-15循环3次）
        addTask({ 100, LOAD, 12, 0, 0, false });
        addTask({ 1100, UNLOAD, 0, 13, 0, false });
        addTask({ 101, LOAD, 12, 0, 0, false });
        addTask({ 1101, UNLOAD, 0, 14, 0, false });
        addTask({ 102, LOAD, 12, 0, 0, false });
        addTask({ 1102, UNLOAD, 0, 15, 0, false });
        addTask({ 103, LOAD, 12, 0, 0, false });
        addTask({ 1103, UNLOAD, 0, 13, 0, false });
        addTask({ 104, LOAD, 12, 0, 0, false });
        addTask({ 1104, UNLOAD, 0, 14, 0, false });
        addTask({ 105, LOAD, 12, 0, 0, false });
        addTask({ 1105, UNLOAD, 0, 15, 0, false });
        addTask({ 106, LOAD, 12, 0, 0, false });
        addTask({ 1106, UNLOAD, 0, 13, 0, false });
        addTask({ 107, LOAD, 12, 0, 0, false });
        addTask({ 1107, UNLOAD, 0, 14, 0, false });
        addTask({ 108, LOAD, 12, 0, 0, false });
        addTask({ 1108, UNLOAD, 0, 15, 0, false });

    }
    else if (carCount == 5) {
        // 任务1-18：从端口16到1,3,5,7,9,11循环

        addTask({ 1, LOAD, 16, 0, 0, false });
        addTask({ 1001, UNLOAD, 0, 1, 0, false });
        addTask({ 2, LOAD, 16, 0, 0, false });
        addTask({ 1002, UNLOAD, 0, 3, 0, false });
        addTask({ 3, LOAD, 16, 0, 0, false });
        addTask({ 1003, UNLOAD, 0, 5, 0, false });
        addTask({ 4, LOAD, 16, 0, 0, false });
        addTask({ 1004, UNLOAD, 0, 7, 0, false });
        addTask({ 5, LOAD, 16, 0, 0, false });
        addTask({ 1005, UNLOAD, 0, 9, 0, false });
        addTask({ 6, LOAD, 16, 0, 0, false });
        addTask({ 1006, UNLOAD, 0, 11, 0, false });
        addTask({ 7, LOAD, 16, 0, 0, false });
        addTask({ 1007, UNLOAD, 0, 1, 0, false });
        addTask({ 8, LOAD, 16, 0, 0, false });
        addTask({ 1008, UNLOAD, 0, 3, 0, false });
        addTask({ 9, LOAD, 16, 0, 0, false });
        addTask({ 1009, UNLOAD, 0, 5, 0, false });
        addTask({ 10, LOAD, 16, 0, 0, false });
        addTask({ 1010, UNLOAD, 0, 7, 0, false });
        addTask({ 11, LOAD, 16, 0, 0, false });
        addTask({ 1011, UNLOAD, 0, 9, 0, false });
        addTask({ 12, LOAD, 16, 0, 0, false });
        addTask({ 1012, UNLOAD, 0, 11, 0, false });
        addTask({ 13, LOAD, 16, 0, 0, false });
        addTask({ 1013, UNLOAD, 0, 1, 0, false });
        addTask({ 14, LOAD, 16, 0, 0, false });
        addTask({ 1014, UNLOAD, 0, 3, 0, false });
        addTask({ 15, LOAD, 16, 0, 0, false });
        addTask({ 1015, UNLOAD, 0, 5, 0, false });
        addTask({ 16, LOAD, 16, 0, 0, false });
        addTask({ 1016, UNLOAD, 0, 7, 0, false });
        addTask({ 17, LOAD, 16, 0, 0, false });
        addTask({ 1017, UNLOAD, 0, 9, 0, false });
        addTask({ 18, LOAD, 16, 0, 0, false });
        addTask({ 1018, UNLOAD, 0, 11, 0, false });

        // 任务19-36：从端口17出发（目标端口按顺序1-18）
        addTask({ 19, LOAD, 17, 0, 2, false });
        addTask({ 1019, UNLOAD, 0, 1, 2, false });
        addTask({ 20, LOAD, 17, 0, 2, false });
        addTask({ 1020, UNLOAD, 0, 3, 2, false });
        addTask({ 21, LOAD, 17, 0, 2, false });
        addTask({ 1021, UNLOAD, 0, 5, 2, false });
        addTask({ 22, LOAD, 17, 0, 2, false });
        addTask({ 1022, UNLOAD, 0, 7, 2, false });
        addTask({ 23, LOAD, 17, 0, 2, false });
        addTask({ 1023, UNLOAD, 0, 9, 2, false });
        addTask({ 24, LOAD, 17, 0, 2, false });
        addTask({ 1024, UNLOAD, 0, 11, 2, false });
        addTask({ 25, LOAD, 17, 0, 2, false });
        addTask({ 1025, UNLOAD, 0, 1, 2, false });
        addTask({ 26, LOAD, 17, 0, 2, false });
        addTask({ 1026, UNLOAD, 0, 3, 2, false });
        addTask({ 27, LOAD, 17, 0, 2, false });
        addTask({ 1027, UNLOAD, 0, 5, 2, false });
        addTask({ 28, LOAD, 17, 0, 2, false });
        addTask({ 1028, UNLOAD, 0, 7, 2, false });
        addTask({ 29, LOAD, 17, 0, 2, false });
        addTask({ 1029, UNLOAD, 0, 9, 2, false });
        addTask({ 30, LOAD, 17, 0, 2, false });
        addTask({ 1030, UNLOAD, 0, 11, 2, false });
        addTask({ 31, LOAD, 17, 0, 2, false });
        addTask({ 1031, UNLOAD, 0, 1, 2, false });
        addTask({ 32, LOAD, 17, 0, 2, false });
        addTask({ 1032, UNLOAD, 0, 3, 2, false });
        addTask({ 33, LOAD, 17, 0, 2, false });
        addTask({ 1033, UNLOAD, 0, 5, 2, false });
        addTask({ 34, LOAD, 17, 0, 2, false });
        addTask({ 1034, UNLOAD, 0, 7, 2, false });
        addTask({ 35, LOAD, 17, 0, 2, false });
        addTask({ 1035, UNLOAD, 0, 9, 2, false });
        addTask({ 36, LOAD, 17, 0, 2, false });
        addTask({ 1036, UNLOAD, 0, 11, 2, false });

        // 任务37-54：从端口18出发（目标端口按顺序1-18）
        addTask({ 37, LOAD, 18, 0, 4, false });
        addTask({ 1037, UNLOAD, 0, 1, 4, false });
        addTask({ 38, LOAD, 18, 0, 4, false });
        addTask({ 1038, UNLOAD, 0, 3, 4, false });
        addTask({ 39, LOAD, 18, 0, 4,false });
        addTask({ 1039, UNLOAD, 0, 5, 4, false });
        addTask({ 40, LOAD, 18, 0, 4, false });
        addTask({ 1040, UNLOAD, 0, 7, 4, false });
        addTask({ 41, LOAD, 18, 0, 4, false });
        addTask({ 1041, UNLOAD, 0, 9, 4, false });
        addTask({ 42, LOAD, 18, 0, 4, false });
        addTask({ 1042, UNLOAD, 0, 11, 4, false });
        addTask({ 43, LOAD, 18, 0, 4, false });
        addTask({ 1043, UNLOAD, 0, 1, 4, false });
        addTask({ 44, LOAD, 18, 0, 4, false });
        addTask({ 1044, UNLOAD, 0, 3, 4, false });
        addTask({ 45, LOAD, 18, 0, 4, false });
        addTask({ 1045, UNLOAD, 0, 5, 4, false });
        addTask({ 46, LOAD, 18, 0, 4, false });
        addTask({ 1046, UNLOAD, 0, 7, 4, false });
        addTask({ 47, LOAD, 18, 0, 4, false });
        addTask({ 1047, UNLOAD, 0, 9, 4, false });
        addTask({ 48, LOAD, 18, 0, 4, false });
        addTask({ 1048, UNLOAD, 0, 11, 4, false });
        addTask({ 49, LOAD, 18, 0, 4, false });
        addTask({ 1049, UNLOAD, 0, 1, 4, false });
        addTask({ 50, LOAD, 18, 0, 4, false });
        addTask({ 1050, UNLOAD, 0, 3, 4, false });
        addTask({ 51, LOAD, 18, 0, 4, false });
        addTask({ 1051, UNLOAD, 0, 5, 4, false });
        addTask({ 52, LOAD, 18, 0, 4, false });
        addTask({ 1052, UNLOAD, 0, 7, 4, false });
        addTask({ 53, LOAD, 18, 0, 4, false });
        addTask({ 1053, UNLOAD, 0, 9, 4, false });
        addTask({ 54, LOAD, 18, 0, 4, false });
        addTask({ 1054, UNLOAD, 0, 11, 4, false });

        addTask({ 55, LOAD, 2, 0, 1, false });
        addTask({ 1055, UNLOAD, 0, 13, 1, false });
        addTask({ 56, LOAD, 2, 0, 1, false });
        addTask({ 1056, UNLOAD, 0, 14, 1, false });
        addTask({ 57, LOAD, 2, 0, 1, false });
        addTask({ 1057, UNLOAD, 0, 15, 1, false });
        addTask({ 58, LOAD, 2, 0, 1, false });
        addTask({ 1058, UNLOAD, 0, 13, 1, false });
        addTask({ 59, LOAD, 2, 0, 1, false });
        addTask({ 1059, UNLOAD, 0, 14, 1, false });
        addTask({ 60, LOAD, 2, 0, 1, false });
        addTask({ 1060, UNLOAD, 0, 15, 1, false });
        addTask({ 61, LOAD, 2, 0, 1, false });
        addTask({ 1061, UNLOAD, 0, 13, 1, false });
        addTask({ 62, LOAD, 2, 0, 1, false });
        addTask({ 1062, UNLOAD, 0, 14, 1, false });
        addTask({ 63, LOAD, 2, 0, 1, false });
        addTask({ 1063, UNLOAD, 0, 15, 1, false });


        // 任务64-72：从端口4出发（目标端口按顺序13-15循环3次）
        addTask({ 64, LOAD, 4, 0, 1, false });
        addTask({ 1064, UNLOAD, 0, 13, 1, false });
        addTask({ 65, LOAD, 4, 0, 1, false });
        addTask({ 1065, UNLOAD, 0, 14, 1, false });
        addTask({ 66, LOAD, 4, 0, 1, false });
        addTask({ 1066, UNLOAD, 0, 15, 1, false });
        addTask({ 67, LOAD, 4, 0, 1, false });
        addTask({ 1067, UNLOAD, 0, 13, 1, false });
        addTask({ 68, LOAD, 4, 0, 1, false });
        addTask({ 1068, UNLOAD, 0, 14, 1, false });
        addTask({ 69, LOAD, 4, 0, 1, false });
        addTask({ 1069, UNLOAD, 0, 15, 1, false });
        addTask({ 70, LOAD, 4, 0, 1, false });
        addTask({ 1070, UNLOAD, 0, 13, 1, false });
        addTask({ 71, LOAD, 4, 0, 1, false });
        addTask({ 1071, UNLOAD, 0, 14, 1, false });
        addTask({ 72, LOAD, 4, 0, 1, false });
        addTask({ 1072, UNLOAD, 0, 15, 1, false });


        // 任务73-81：从端口6出发（目标端口按顺序13-15循环3次）
        addTask({ 73, LOAD, 6, 0, 1, false });
        addTask({ 1073, UNLOAD, 0, 13, 1, false });
        addTask({ 74, LOAD, 6, 0, 1, false });
        addTask({ 1074, UNLOAD, 0, 14, 1, false });
        addTask({ 75, LOAD, 6, 0, 1, false });
        addTask({ 1075, UNLOAD, 0, 15, 1, false });
        addTask({ 76, LOAD, 6, 0, 1, false });
        addTask({ 1076, UNLOAD, 0, 13, 1, false });
        addTask({ 77, LOAD, 6, 0, 1, false });
        addTask({ 1077, UNLOAD, 0, 14, 1, false });
        addTask({ 78, LOAD, 6, 0, 1, false });
        addTask({ 1078, UNLOAD, 0, 15, 1, false });
        addTask({ 79, LOAD, 6, 0, 1, false });
        addTask({ 1079, UNLOAD, 0, 13, 1, false });
        addTask({ 80, LOAD, 6, 0, 1, false });
        addTask({ 1080, UNLOAD, 0, 14, 1, false });
        addTask({ 81, LOAD, 6, 0, 1, false });
        addTask({ 1081, UNLOAD, 0, 15, 1, false });


        // 任务82-90：从端口8出发（目标端口按顺序13-15循环3次）
        addTask({ 82, LOAD, 8, 0, 3, false });
        addTask({ 1082, UNLOAD, 0, 13, 3, false });
        addTask({ 83, LOAD, 8, 0, 3, false });
        addTask({ 1083, UNLOAD, 0, 14, 3, false });
        addTask({ 84, LOAD, 8, 0, 3, false });
        addTask({ 1084, UNLOAD, 0, 15, 3, false });
        addTask({ 85, LOAD, 8, 0, 3, false });
        addTask({ 1085, UNLOAD, 0, 13, 3, false });
        addTask({ 86, LOAD, 8, 0, 3, false });
        addTask({ 1086, UNLOAD, 0, 14, 3, false });
        addTask({ 87, LOAD, 8, 0, 3, false });
        addTask({ 1087, UNLOAD, 0, 15, 3, false });
        addTask({ 88, LOAD, 8, 0, 3, false });
        addTask({ 1088, UNLOAD, 0, 13, 3, false });
        addTask({ 89, LOAD, 8, 0, 3, false });
        addTask({ 1089, UNLOAD, 0, 14, 3, false });
        addTask({ 90, LOAD, 8, 0, 3, false });
        addTask({ 1090, UNLOAD, 0, 15, 3, false });


        // 任务91-99：从端口10出发（目标端口按顺序13-15循环3次）
        addTask({ 91, LOAD, 10, 0, 3, false });
        addTask({ 1091, UNLOAD, 0, 13, 3, false });
        addTask({ 92, LOAD, 10, 0, 3, false });
        addTask({ 1092, UNLOAD, 0, 14, 3, false });
        addTask({ 93, LOAD, 10, 0, 3, false });
        addTask({ 1093, UNLOAD, 0, 15, 3, false });
        addTask({ 94, LOAD, 10, 0, 3, false });
        addTask({ 1094, UNLOAD, 0, 13, 3, false });
        addTask({ 95, LOAD, 10, 0, 3, false });
        addTask({ 1095, UNLOAD, 0, 14, 3, false });
        addTask({ 96, LOAD, 10, 0, 3, false });
        addTask({ 1096, UNLOAD, 0, 15, 3, false });
        addTask({ 97, LOAD, 10, 0, 3, false });
        addTask({ 1097, UNLOAD, 0, 13, 3, false });
        addTask({ 98, LOAD, 10, 0, 3, false });
        addTask({ 1098, UNLOAD, 0, 14, 3, false });
        addTask({ 99, LOAD, 10, 0, 3, false });
        addTask({ 1099, UNLOAD, 0, 15, 3, false });

        // 任务100-108：从端口12出发（目标端口按顺序13-15循环3次）
        addTask({ 100, LOAD, 12, 0, 3, false });
        addTask({ 1100, UNLOAD, 0, 13, 3, false });
        addTask({ 101, LOAD, 12, 0, 3, false });
        addTask({ 1101, UNLOAD, 0, 14, 3, false });
        addTask({ 102, LOAD, 12, 0, 3, false });
        addTask({ 1102, UNLOAD, 0, 15, 3, false });
        addTask({ 103, LOAD, 12, 0, 3, false });
        addTask({ 1103, UNLOAD, 0, 13, 3, false });
        addTask({ 104, LOAD, 12, 0, 3, false });
        addTask({ 1104, UNLOAD, 0, 14, 3, false });
        addTask({ 105, LOAD, 12, 0, 3, false });
        addTask({ 1105, UNLOAD, 0, 15, 3, false });
        addTask({ 106, LOAD, 12, 0, 3, false });
        addTask({ 1106, UNLOAD, 0, 13, 3, false });
        addTask({ 107, LOAD, 12, 0, 3, false });
        addTask({ 1107, UNLOAD, 0, 14, 3, false });
        addTask({ 108, LOAD, 12, 0, 3, false });
        addTask({ 1108, UNLOAD, 0, 15, 3, false });
    }

    else if (carCount == 7) {
        // 任务1-18：从端口16到1, 3,5,7,9,11循环

        addTask({ 1, LOAD, 16, 0, 1, false });
        addTask({ 1001, UNLOAD, 0, 1, 1, false });
        addTask({ 2, LOAD, 16, 0, 1, false });
        addTask({ 1002, UNLOAD, 0, 3, 1, false });
        addTask({ 3, LOAD, 16, 0, 1, false });
        addTask({ 1003, UNLOAD, 0, 5, 1, false });
        addTask({ 4, LOAD, 16, 0, 1, false });
        addTask({ 1004, UNLOAD, 0, 7, 1, false });
        addTask({ 5, LOAD, 16, 0, 1, false });
        addTask({ 1005, UNLOAD, 0, 9, 1, false });
        addTask({ 6, LOAD, 16, 0, 1, false });
        addTask({ 1006, UNLOAD, 0, 11, 1, false });
        addTask({ 7, LOAD, 16, 0, 1, false });
        addTask({ 1007, UNLOAD, 0, 1, 1, false });
        addTask({ 8, LOAD, 16, 0, 1, false });
        addTask({ 1008, UNLOAD, 0, 3, 1, false });
        addTask({ 9, LOAD, 16, 0, 1, false });
        addTask({ 1009, UNLOAD, 0, 5, 1, false });
        addTask({ 10, LOAD, 16, 0, 1, false });
        addTask({ 1010, UNLOAD, 0, 7, 1, false });
        addTask({ 11, LOAD, 16, 0, 1, false });
        addTask({ 1011, UNLOAD, 0, 9, 1, false });
        addTask({ 12, LOAD, 16, 0, 1, false });
        addTask({ 1012, UNLOAD, 0, 11, 1, false });
        addTask({ 13, LOAD, 16, 0, 1, false });
        addTask({ 1013, UNLOAD, 0, 1, 1, false });
        addTask({ 14, LOAD, 16, 0, 1, false });
        addTask({ 1014, UNLOAD, 0, 3, 1, false });
        addTask({ 15, LOAD, 16, 0, 1, false });
        addTask({ 1015, UNLOAD, 0, 5, 1, false });
        addTask({ 16, LOAD, 16, 0, 1, false });
        addTask({ 1016, UNLOAD, 0, 7, 1, false });
        addTask({ 17, LOAD, 16, 0, 1, false });
        addTask({ 1017, UNLOAD, 0, 9, 1, false });
        addTask({ 18, LOAD, 16, 0, 1, false });
        addTask({ 1018, UNLOAD, 0, 11, 1, false });

        // 任务19-36：从端口17出发（目标端口按顺序1-18）
        addTask({ 19, LOAD, 17, 0, 3, false });
        addTask({ 1019, UNLOAD, 0, 1, 3, false });
        addTask({ 20, LOAD, 17, 0, 3, false });
        addTask({ 1020, UNLOAD, 0, 3, 3, false });
        addTask({ 21, LOAD, 17, 0, 3, false });
        addTask({ 1021, UNLOAD, 0, 5, 3, false });
        addTask({ 22, LOAD, 17, 0, 3, false });
        addTask({ 1022, UNLOAD, 0, 7, 3, false });
        addTask({ 23, LOAD, 17, 0, 3, false });
        addTask({ 1023, UNLOAD, 0, 9, 3, false });
        addTask({ 24, LOAD, 17, 0, 3, false });
        addTask({ 1024, UNLOAD, 0, 11, 3, false });
        addTask({ 25, LOAD, 17, 0, 3, false });
        addTask({ 1025, UNLOAD, 0, 1, 3, false });
        addTask({ 26, LOAD, 17, 0, 3, false });
        addTask({ 1026, UNLOAD, 0, 3, 3, false });
        addTask({ 27, LOAD, 17, 0, 3, false });
        addTask({ 1027, UNLOAD, 0, 5, 3, false });
        addTask({ 28, LOAD, 17, 0, 3, false });
        addTask({ 1028, UNLOAD, 0, 7, 3, false });
        addTask({ 29, LOAD, 17, 0, 3, false });
        addTask({ 1029, UNLOAD, 0, 9, 3, false });
        addTask({ 30, LOAD, 17, 0, 3, false });
        addTask({ 1030, UNLOAD, 0, 11, 3, false });
        addTask({ 31, LOAD, 17, 0, 3, false });
        addTask({ 1031, UNLOAD, 0, 1, 3, false });
        addTask({ 32, LOAD, 17, 0, 3, false });
        addTask({ 1032, UNLOAD, 0, 3, 3, false });
        addTask({ 33, LOAD, 17, 0, 3, false });
        addTask({ 1033, UNLOAD, 0, 5, 3, false });
        addTask({ 34, LOAD, 17, 0, 3, false });
        addTask({ 1034, UNLOAD, 0, 7, 3, false });
        addTask({ 35, LOAD, 17, 0, 3, false });
        addTask({ 1035, UNLOAD, 0, 9, 3, false });
        addTask({ 36, LOAD, 17, 0, 3, false });
        addTask({ 1036, UNLOAD, 0, 11, 3, false });

        // 任务37-54：从端口18出发（目标端口按顺序1-18）
        addTask({ 37, LOAD, 18, 0, 5, false });
        addTask({ 1037, UNLOAD, 0, 1, 5, false });
        addTask({ 38, LOAD, 18, 0, 5, false });
        addTask({ 1038, UNLOAD, 0, 3, 5, false });
        addTask({ 39, LOAD, 18, 0, 5,false });
        addTask({ 1039, UNLOAD, 0, 5, 5, false });
        addTask({ 40, LOAD, 18, 0, 5, false });
        addTask({ 1040, UNLOAD, 0, 7, 5, false });
        addTask({ 41, LOAD, 18, 0, 5, false });
        addTask({ 1041, UNLOAD, 0, 9, 5, false });
        addTask({ 42, LOAD, 18, 0, 5, false });
        addTask({ 1042, UNLOAD, 0, 11, 5, false });
        addTask({ 43, LOAD, 18, 0, 5, false });
        addTask({ 1043, UNLOAD, 0, 1, 5, false });
        addTask({ 44, LOAD, 18, 0, 5, false });
        addTask({ 1044, UNLOAD, 0, 3, 5, false });
        addTask({ 45, LOAD, 18, 0, 5, false });
        addTask({ 1045, UNLOAD, 0, 5, 5, false });
        addTask({ 46, LOAD, 18, 0, 5, false });
        addTask({ 1046, UNLOAD, 0, 7, 5, false });
        addTask({ 47, LOAD, 18, 0, 5, false });
        addTask({ 1047, UNLOAD, 0, 9, 5, false });
        addTask({ 48, LOAD, 18, 0, 5, false });
        addTask({ 1048, UNLOAD, 0, 11, 5, false });
        addTask({ 49, LOAD, 18, 0, 5, false });
        addTask({ 1049, UNLOAD, 0, 1, 5, false });
        addTask({ 50, LOAD, 18, 0, 5, false });
        addTask({ 1050, UNLOAD, 0, 3, 5, false });
        addTask({ 51, LOAD, 18, 0, 5, false });
        addTask({ 1051, UNLOAD, 0, 5, 5, false });
        addTask({ 52, LOAD, 18, 0, 5, false });
        addTask({ 1052, UNLOAD, 0, 7, 5, false });
        addTask({ 53, LOAD, 18, 0, 5, false });
        addTask({ 1053, UNLOAD, 0, 9, 5, false });
        addTask({ 54, LOAD, 18, 0, 5, false });
        addTask({ 1054, UNLOAD, 0, 11, 5, false });

        addTask({ 55, LOAD, 2, 0, 0, false });
        addTask({ 1055, UNLOAD, 0, 13, 0, false });
        addTask({ 56, LOAD, 2, 0, 0, false });
        addTask({ 1056, UNLOAD, 0, 14, 0, false });
        addTask({ 57, LOAD, 2, 0, 0, false });
        addTask({ 1057, UNLOAD, 0, 15, 0, false });
        addTask({ 58, LOAD, 2, 0, 0, false });
        addTask({ 1058, UNLOAD, 0, 13, 0, false });
        addTask({ 59, LOAD, 2, 0, 0, false });
        addTask({ 1059, UNLOAD, 0, 14, 0, false });
        addTask({ 60, LOAD, 2, 0, 0, false });
        addTask({ 1060, UNLOAD, 0, 15, 0, false });
        addTask({ 61, LOAD, 2, 0, 0, false });
        addTask({ 1061, UNLOAD, 0, 13, 0, false });
        addTask({ 62, LOAD, 2, 0, 0, false });
        addTask({ 1062, UNLOAD, 0, 14, 0, false });
        addTask({ 63, LOAD, 2, 0, 0, false });
        addTask({ 1063, UNLOAD, 0, 15, 0, false });


        // 任务64-72：从端口4出发（目标端口按顺序13-15循环3次）
        addTask({ 64, LOAD, 4, 0, 0, false });
        addTask({ 1064, UNLOAD, 0, 13, 0, false });
        addTask({ 65, LOAD, 4, 0, 0, false });
        addTask({ 1065, UNLOAD, 0, 14, 0, false });
        addTask({ 66, LOAD, 4, 0, 0, false });
        addTask({ 1066, UNLOAD, 0, 15, 0, false });
        addTask({ 67, LOAD, 4, 0, 0, false });
        addTask({ 1067, UNLOAD, 0, 13, 0, false });
        addTask({ 68, LOAD, 4, 0, 0, false });
        addTask({ 1068, UNLOAD, 0, 14, 0, false });
        addTask({ 69, LOAD, 4, 0, 0, false });
        addTask({ 1069, UNLOAD, 0, 15, 0, false });
        addTask({ 70, LOAD, 4, 0, 0, false });
        addTask({ 1070, UNLOAD, 0, 13, 0, false });
        addTask({ 71, LOAD, 4, 0, 0, false });
        addTask({ 1071, UNLOAD, 0, 14, 0, false });
        addTask({ 72, LOAD, 4, 0, 0, false });
        addTask({ 1072, UNLOAD, 0, 15, 0, false });


        // 任务73-81：从端口6出发（目标端口按顺序13-15循环3次）
        addTask({ 73, LOAD, 6, 0, 2, false });
        addTask({ 1073, UNLOAD, 0, 13, 2, false });
        addTask({ 74, LOAD, 6, 0, 2, false });
        addTask({ 1074, UNLOAD, 0, 14, 2, false });
        addTask({ 75, LOAD, 6, 0, 2, false });
        addTask({ 1075, UNLOAD, 0, 15, 2, false });
        addTask({ 76, LOAD, 6, 0, 2, false });
        addTask({ 1076, UNLOAD, 0, 13, 2, false });
        addTask({ 77, LOAD, 6, 0, 2, false });
        addTask({ 1077, UNLOAD, 0, 14, 2, false });
        addTask({ 78, LOAD, 6, 0, 2, false });
        addTask({ 1078, UNLOAD, 0, 15, 2, false });
        addTask({ 79, LOAD, 6, 0, 2, false });
        addTask({ 1079, UNLOAD, 0, 13, 2, false });
        addTask({ 80, LOAD, 6, 0, 2, false });
        addTask({ 1080, UNLOAD, 0, 14, 2, false });
        addTask({ 81, LOAD, 6, 0, 2, false });
        addTask({ 1081, UNLOAD, 0, 15, 2, false });


        // 任务82-90：从端口8出发（目标端口按顺序13-15循环3次）
        addTask({ 82, LOAD, 8, 0, 2, false });
        addTask({ 1082, UNLOAD, 0, 13, 2, false });
        addTask({ 83, LOAD, 8, 0, 2, false });
        addTask({ 1083, UNLOAD, 0, 14, 2, false });
        addTask({ 84, LOAD, 8, 0, 2, false });
        addTask({ 1084, UNLOAD, 0, 15, 2, false });
        addTask({ 85, LOAD, 8, 0, 2, false });
        addTask({ 1085, UNLOAD, 0, 13, 2, false });
        addTask({ 86, LOAD, 8, 0, 2, false });
        addTask({ 1086, UNLOAD, 0, 14, 2, false });
        addTask({ 87, LOAD, 8, 0, 2, false });
        addTask({ 1087, UNLOAD, 0, 15, 2, false });
        addTask({ 88, LOAD, 8, 0, 2, false });
        addTask({ 1088, UNLOAD, 0, 13, 2, false });
        addTask({ 89, LOAD, 8, 0, 2, false });
        addTask({ 1089, UNLOAD, 0, 14, 2, false });
        addTask({ 90, LOAD, 8, 0, 2, false });
        addTask({ 1090, UNLOAD, 0, 15, 2, false });


        // 任务91-99：从端口10出发（目标端口按顺序13-15循环3次）
        addTask({ 91, LOAD, 10, 0, 4, false });
        addTask({ 1091, UNLOAD, 0, 13, 4, false });
        addTask({ 92, LOAD, 10, 0, 4, false });
        addTask({ 1092, UNLOAD, 0, 14, 4, false });
        addTask({ 93, LOAD, 10, 0, 4, false });
        addTask({ 1093, UNLOAD, 0, 15, 4, false });
        addTask({ 94, LOAD, 10, 0, 4, false });
        addTask({ 1094, UNLOAD, 0, 13, 4, false });
        addTask({ 95, LOAD, 10, 0, 4, false });
        addTask({ 1095, UNLOAD, 0, 14, 4, false });
        addTask({ 96, LOAD, 10, 0, 4, false });
        addTask({ 1096, UNLOAD, 0, 15, 4, false });
        addTask({ 97, LOAD, 10, 0, 4, false });
        addTask({ 1097, UNLOAD, 0, 13, 4, false });
        addTask({ 98, LOAD, 10, 0, 4, false });
        addTask({ 1098, UNLOAD, 0, 14, 4, false });
        addTask({ 99, LOAD, 10, 0, 4, false });
        addTask({ 1099, UNLOAD, 0, 15, 4, false });

        // 任务100-108：从端口12出发（目标端口按顺序13-15循环3次）
        addTask({ 100, LOAD, 12, 0, 6, false });
        addTask({ 1100, UNLOAD, 0, 13, 6, false });
        addTask({ 101, LOAD, 12, 0, 6, false });
        addTask({ 1101, UNLOAD, 0, 14, 6, false });
        addTask({ 102, LOAD, 12, 0, 6, false });
        addTask({ 1102, UNLOAD, 0, 15, 6, false });
        addTask({ 103, LOAD, 12, 0, 6, false });
        addTask({ 1103, UNLOAD, 0, 13, 6, false });
        addTask({ 104, LOAD, 12, 0, 6, false });
        addTask({ 1104, UNLOAD, 0, 14, 6, false });
        addTask({ 105, LOAD, 12, 0, 6, false });
        addTask({ 1105, UNLOAD, 0, 15, 6, false });
        addTask({ 106, LOAD, 12, 0, 6, false });
        addTask({ 1106, UNLOAD, 0, 13, 6, false });
        addTask({ 107, LOAD, 12, 0, 6, false });
        addTask({ 1107, UNLOAD, 0, 14, 6, false });
        addTask({ 108, LOAD, 12, 0, 6, false });
        addTask({ 1108, UNLOAD, 0, 15, 6, false });
    }
    // ================== 结束任务分配 ==================

    simulate(carCount); // 将车辆数量传递给simulate函数
    return 0;
}