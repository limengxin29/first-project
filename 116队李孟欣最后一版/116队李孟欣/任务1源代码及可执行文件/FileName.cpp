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
const double MIN_SAFE_DISTANCE = 4500 * SCALE;  // 最小安全距离（像素）- 2200毫米转换为像素
const double BASE_SAFE_DISTANCE = 4500 * SCALE; // 基础安全距离（像素）- 2200毫米转换为像素
const double MAX_ACCEL = 15.0;         // 固定加速度（像素/秒?）
const double MAX_DECEL = 15.0;         // 固定减速度（像素/秒?）
const double REACTION_TIME = 0.3;      // 反应时间（秒）
const double PORT_WIDTH = 1100 * SCALE;  // 端口宽度（像素）
const double PORT_HEIGHT = 30;         // 端口高度（像素）
const double CAR_LENGTH = 2000 * SCALE;  // 车辆长度（像素）

// 新增：端口停留相关参数
const int PORT_WAIT_MIN = 2;           // 最小停留时间（秒）
const int PORT_WAIT_MAX = 5;           // 最大停留时间（秒）
const double PORT_TOLERANCE = 50 * SCALE;  // 端口位置容差（像素）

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
    double last_speed;        // 上一时刻速度
    double accel_start_time;  // 加速开始时间
    double decel_start_time;  // 减速开始时间
    double accel_start_speed; // 加速开始速度
    double decel_start_speed; // 减速开始速度
    bool is_accelerating = false; // 当前是否在加速
    bool is_decelerating = false; // 当前是否在减速

    // 记录完整的加减速过程：{开始时间, 开始速度, 结束时间, 结束速度}
    vector<tuple<double, double, double, double>> accel_log; // 加速记录
    vector<tuple<double, double, double, double>> decel_log; // 减速记录
};

// 端口结构体
struct Port {
    int number;             // 端口编号
    double position;        // 在轨道上的位置（像素）
    bool is_upper;          // 是否在上部轨道
    bool is_occupied;       // 是否被占用
};

// 轨道点结构体
struct TrackPoint {
    double x, y;
    double distance;        // 累计距离
};

// 全局变量
vector<TrackPoint> track_path;       // 预先生成的轨道路径
vector<ShuttleCar> cars;             // 车辆列表
vector<double> carMaxStraightSpeeds; // 每辆车的直道最大速度
vector<Port> ports;                  // 所有端口
double dt = 0.016;                   // 时间步长（秒）
double simulation_time = 0.0;        // 模拟总时间
// 全局变量
double simulation_speed = 1.0;  // 仿真速度因子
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

// 初始化端口
void initializePorts() {
    double x = 100 + SCALE * 3250;
    double y = Y_CENTER - (RADIUS_MM + TRACK_WIDTH / 2) * SCALE - PORT_HEIGHT;
    int spacing[] = { 0, 1300, 2500, 1300, 2500, 1300, 2500, 1300, 2500, 1300, 2500, 1300 };

    // 上部端口
    for (int i = 0; i < 12; ++i) {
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

        ports.push_back({ i + 1, position, true, false });
        if (i < 11) x += spacing[i + 1] * SCALE + PORT_WIDTH;
    }

    // 下部端口
    x = 100 + SCALE * 7450;
    y = Y_CENTER + (RADIUS_MM + TRACK_WIDTH / 2) * SCALE;
    spacing[0] = 0; spacing[1] = 1900; spacing[2] = 1900; spacing[3] = 10900; spacing[4] = 1900; spacing[5] = 1900;

    for (int i = 0; i < 6; ++i) {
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

        ports.push_back({ 18 - i, position, false, false });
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

// 选择一个随机端口
int selectRandomPort(const ShuttleCar& car) {
    // 过滤掉已被占用的端口
    vector<int> available_ports;
    for (const auto& port : ports) {
        if (!port.is_occupied) {
            available_ports.push_back(port.number);
        }
    }

    // 如果没有可用端口，返回-1
    if (available_ports.empty()) {
        return -1;
    }

    // 随机选择一个可用端口
    int random_index = rand() % available_ports.size();
    return available_ports[random_index];
}

// 获取端口信息
Port getPortInfo(int port_number) {
    for (const auto& port : ports) {
        if (port.number == port_number) {
            return port;
        }
    }
    return { -1, 0.0, false, false };
}

// 控制台设置每辆车的直道最大速度
void setupCarSpeeds() {
    cout << "===== 穿梭车速度配置 =====" << endl;
    cout << "请为每辆穿梭车设置直道最大速度 (像素/秒)" << endl;

    for (int i = 0; i < 3; i++) {
        double speed;
        bool valid = false;

        while (!valid) {
            cout << "请输入车辆" << i << "的直道最大速度 (范围 0-80): ";
            cin >> speed;

            if (cin.fail()) {
                cin.clear();
                cin.ignore(numeric_limits<streamsize>::max(), '\n');
                cout << "输入无效，请输入一个数字。" << endl;
            }
            else if (speed < 0 || speed > 80) {
                cout << "速度必须在0-80范围内，请重新输入。" << endl;
            }
            else {
                valid = true;
            }
        }

        carMaxStraightSpeeds.push_back(speed);
        cout << "车辆" << i << "的直道最大速度已设置为: " << speed << " 像素/秒" << endl;
    }

    cout << "===== 配置完成 =====" << endl << endl;
    system("pause");
}

// 动态调速核心逻辑（考虑端口停留）
void adjustSpeed(ShuttleCar& car) {
    // 修复：声明并初始化prev_speed
    double prev_speed = car.speed;

    car.is_in_curve = isInCurve(car.distance);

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
        // 随机决定是否前往端口（概率5%）
        if ((rand() % 1000) < 5) {
            int port_number = selectRandomPort(car);
            if (port_number != -1) {
                car.target_port = port_number;
                car.state = APPROACHING;
                cout << "车辆" << car.id << " 前往端口" << port_number << endl;
            }
        }
        break;
    }

    case APPROACHING: {
        // 找到目标端口
        Port target_port = getPortInfo(car.target_port);
        if (target_port.number == -1) {
            car.state = MOVING;
            break;
        }

        // 计算到端口的距离
        double delta = target_port.position - car.distance;
        if (delta < 0) delta += TRACK_LENGTH;  // 环形轨道处理

        // 动态计算安全减速距离
        double safe_decel_dist = (car.speed * car.speed) / (2 * MAX_DECEL); // v? / 2a
        double reaction_dist = car.speed * REACTION_TIME; // 反应距离
        double total_safe_dist = safe_decel_dist + reaction_dist + 50 * SCALE; // 额外缓冲

        // 基于剩余距离动态调整目标速度
        if (delta < total_safe_dist) {
            // 计算到达端口时刚好停止的目标速度
            double ideal_speed = sqrt(2 * MAX_DECEL * max(0.0, delta - PORT_TOLERANCE));
            target_speed = min(target_speed, ideal_speed);
        }

        // 如果到达端口附近，停止并开始等待
        if (delta < PORT_TOLERANCE) {
            car.speed = 0.0;
            car.state = WAITING;
            car.wait_start_time = simulation_time;
            car.wait_duration = PORT_WAIT_MIN + (rand() % (PORT_WAIT_MAX - PORT_WAIT_MIN + 1));
            car.stop_count++; // 停车次数+1
            target_port.is_occupied = true;
            cout << "车辆" << car.id << " 到达端口" << target_port.number
                << "，开始等待 " << car.wait_duration << " 秒" << endl;
        }
        break;
    }

    case WAITING: {
        // 保持静止
        car.speed = 0.0;

        // 检查是否等待时间结束
        if (simulation_time - car.wait_start_time >= car.wait_duration) {
            car.state = DEPARTING;
            cout << "车辆" << car.id << " 离开端口" << car.target_port << endl;
        }
        break;
    }

    case DEPARTING: {
        // 离开端口时重置加减速状态（如果需要）
        car.is_accelerating = false;
        car.is_decelerating = false;
        // 离开端口，标记端口为未占用
        Port target_port = getPortInfo(car.target_port);
        if (target_port.number != -1) {
            target_port.is_occupied = false;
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
    // 新增：速度变化记录模块
    static const double SPEED_THRESHOLD = 0.5;  // 速度变化阈值（像素/秒）

    // 计算速度变化量
    double actual_speed_change = car.speed - prev_speed;

    // 检测加速开始（过滤微小波动）
    if (actual_speed_change > SPEED_THRESHOLD && !car.is_accelerating) {
        car.accel_start_time = simulation_time;
        car.accel_start_speed = prev_speed;
        car.is_accelerating = true;
        cout << "车辆" << car.id << " 加速开始：时间 " << simulation_time
            << "s，速度 " << prev_speed << "px/s" << endl;
    }

    // 检测减速开始（过滤微小波动）
    if (actual_speed_change < -SPEED_THRESHOLD && !car.is_decelerating) {
        car.decel_start_time = simulation_time;
        car.decel_start_speed = prev_speed;
        car.is_decelerating = true;
        cout << "车辆" << car.id << " 减速开始：时间 " << simulation_time
            << "s，速度 " << prev_speed << "px/s" << endl;
    }

    // 检测加速结束
    if ((actual_speed_change <= SPEED_THRESHOLD && car.is_accelerating) || car.state == WAITING) {
        car.accel_log.push_back({
            car.accel_start_time,
            car.accel_start_speed,
            simulation_time,
            car.speed
            });
        car.is_accelerating = false;
        cout << "车辆" << car.id << " 加速结束：时间 " << simulation_time
            << "s，速度从 " << car.accel_start_speed
            << "→" << car.speed << "px/s" << endl;
    }

    // 检测减速结束
    if ((actual_speed_change >= -SPEED_THRESHOLD && car.is_decelerating) || car.state == WAITING) {
        car.decel_log.push_back({
            car.decel_start_time,
            car.decel_start_speed,
            simulation_time,
            car.speed
            });
        car.is_decelerating = false;
        cout << "车辆" << car.id << " 减速结束：时间 " << simulation_time
            << "s，速度从 " << car.decel_start_speed
            << "→" << car.speed << "px/s" << endl;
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
    // 绘制端口矩形
    COLORREF fill_color = is_occupied ? RGB(255, 100, 100) : LIGHTGRAY;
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
        bool is_occupied = false;
        for (const auto& port : ports) {
            if (port.number == i + 1) {
                is_occupied = port.is_occupied;
                break;
            }
        }
        drawPort(x, y, true, i + 1, is_occupied);
        if (i < 11) x += spacing[i + 1] * SCALE + PORT_WIDTH;
    }
}

// 绘制下方端口
void drawLowerPorts() {
    double x = 100 + SCALE * 7450;
    double y = Y_CENTER + (RADIUS_MM + TRACK_WIDTH / 2) * SCALE + 20;
    int spacing[] = { 0, 1900, 1900, 10900, 1900, 1900 };

    for (int i = 0; i < 6; ++i) {
        bool is_occupied = false;
        for (const auto& port : ports) {
            if (port.number == 18 - i) {
                is_occupied = port.is_occupied;
                break;
            }
        }
        drawPort(x, y, false, 18 - i, is_occupied);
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
        info += L"等待 " + to_wstring((int)(car.wait_duration - (simulation_time - car.wait_start_time))) + L"s";
        break;
    case DEPARTING:
        info += L"离开";
        break;
    default:
        info += L"未知";
    }

    info += L"]";
    outtextxy(pos.x - 60, pos.y - 40, info.c_str());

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
    swprintf_s(time_str, L"仿真时间: %02d:%02d:%02d   倍速: %d%% [%s]",
        hours, minutes, seconds,
        (int)(simulation_speed * 100),
        L"1-4调整");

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
void initializeCars() {
    srand(static_cast<unsigned int>(time(nullptr)));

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

    cars.resize(3);
    for (int i = 0; i < 3; i++) {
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
            0   ,                    // stop_count 初始为0
            0.0,                        // 新增：last_speed初始化为0
            false,                      // 新增：初始未加速
            false,                      // 新增：初始未减速
            {},                         // 新增：加速日志初始为空
            {}                          // 新增：减速日志初始为空
        };
    }
}

// 主模拟函数
void simulate() {
    initgraph(WIN_WIDTH, WIN_HEIGHT);
    setbkcolor(WHITE);
    cleardevice();

    // 生成轨道路径
    track_path = generateTrack();

    // 初始化端口
    initializePorts();

    // 初始化车辆
    initializeCars();

    DWORD last_time = GetTickCount();
    BeginBatchDraw();

    while (!_kbhit()) {
        // 处理键盘输入（速度控制）
        if (GetAsyncKeyState(0x31) & 0x8000) {  // 数字键1
            simulation_speed = 0.5;
            Sleep(200);  // 防抖
        }
        if (GetAsyncKeyState(0x32) & 0x8000) {  // 数字键2
            simulation_speed = 1.0;
            Sleep(200);
        }
        if (GetAsyncKeyState(0x33) & 0x8000) {  // 数字键3
            simulation_speed = 2.0;
            Sleep(200);
        }
        if (GetAsyncKeyState(0x34) & 0x8000) {  // 数字键4
            simulation_speed = 5.0;
            Sleep(200);
        }

        // 计算时间步长
        DWORD current_time = GetTickCount();
        dt = (current_time - last_time) / 1000.0 * simulation_speed;
        dt = min(dt, 0.05);  // 限制最大时间步长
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
                car.run_time += dt * simulation_speed; // elapsed是时间步长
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
    // 配置车辆速度
    setupCarSpeeds();

    // 启动模拟
    simulate();
    return 0;
}