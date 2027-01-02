"""Write the gallery of the front page in four languages, with the numbers that gallery/run.py measured."""
import json
import pathlib
import re

ROOT = pathlib.Path(__file__).parents[1]
N = json.loads((ROOT / "gallery" / "results" / "numbers.json").read_text("utf-8"))
LANGUAGES = {"ko": "", "en": ".en", "ja": ".ja", "zh": ".zh"}
TOPICS = {
    "astar": ("A*", "03_planning/01_astar"), "hybrid_astar": ("Hybrid A*", "03_planning/02_hybrid_astar"),
    "rrt": ("RRT", "03_planning/03_rrt_star"), "rrt_star": ("RRT*", "03_planning/03_rrt_star"),
    "lattice": ("Frenet Lattice", "03_planning/04_frenet_lattice"), "path_qp": ("Path QP", "03_planning/05_path_optimization"),
    "pid": ("PID", "02_control/01_pid"), "pure_pursuit": ("Pure Pursuit", "02_control/02_pure_pursuit"), "stanley": ("Stanley", "02_control/03_stanley"),
    "lqr": ("LQR", "02_control/04_lqr"), "mpc": ("MPC", "02_control/05_mpc"),
    "dqn": ("DQN", "05_learning/01_dqn"), "ppo": ("PPO", "05_learning/02_ppo"), "sac": ("SAC", "05_learning/03_sac"),
    "kalman": ("Kalman Filter", "04_estimation/01_kalman_filter"), "eskf": ("ESKF", "04_estimation/04_eskf"),
    "ekf": ("EKF", "04_estimation/02_ekf_ukf"), "ukf": ("UKF", "04_estimation/02_ekf_ukf"), "particle": ("Particle Filter", "04_estimation/03_particle_filter")}
FILMS = ["02_control/06_comparison", "03_planning/02_hybrid_astar", "02_control/07_safety_filter", "04_estimation/03_particle_filter"]
OTHERS = {"Dynamic Bicycle Model": "01_vehicle_models/02_dynamic_bicycle", "CBF / RSS": "02_control/07_safety_filter",
          "ST Graph": "03_planning/07_speed_planning", "IMM": "06_prediction/01_imm", "IDM / MOBIL": "06_prediction/02_idm_mobil",
          "Full stack": "07_integration/01_full_stack"}
TEXT = {
    "ko": {
        "title": "## 한눈에 보기", "doc": "문서", "carla": "CARLA",
        "hero": "통합 주행 스택이 CARLA(Car Learning to Act, 자율주행 시뮬레이터)의 도심을 달리는 모습, 3배속. 8번 달려 충돌과 차선 이탈이 한 번도 없었습니다. <a href=\"08_carla/07_integration/01_full_stack/README.md\">자세히</a>",
        "intro": "한 묶음 안에서는 모든 기술이 **같은 상황**을 풉니다. 이름을 누르면 수식과 구현이 있는 문서로, CARLA를 누르면 같은 기술을 시뮬레이터의 도시에서 시험한 문서로 갑니다. 아래 네 묶음의 영상과 숫자는 [gallery/run.py](gallery/run.py)가 만듭니다.",
        "space": ("### 경로 찾기: 벽 두 개를 돌아 목표까지", "출발과 목표, 차가 모두 같습니다. 하늘색은 탐색한 곳, 점선은 계획한 경로, 파란 선은 차가 실제로 지나간 길입니다. 차가 벽에 닿으면 빨갛게 변합니다."),
        "road": ("### 도로에서 피하기: 장애물 3개, 10 m/s", "하늘색은 비교한 후보입니다. 두 방법 모두 부딪히지 않고 지나갑니다."),
        "tracking": ("### 경로 따라가기: 굽은 길, 10 m/s, 1 m 벗어난 출발", "제어기 5종과 학습한 정책 3종입니다. 정책은 직선에서만 배웠으므로 커브에 필요한 조향각은 바깥에서 더해 줍니다. 오차는 출발 3초 뒤부터 잰 횡오차의 RMS(Root Mean Square, 제곱평균제곱근)입니다. 3 m 벗어나 출발하면 PID만 길을 잃습니다."),
        "localisation": ("### 내 위치 찾기: 같은 길을 30초 달리기", "초록 차가 실제 위치, 파란 선이 추정, 주황 원이 필터가 믿는 범위입니다. 센서가 다르므로 같은 센서끼리 비교하세요. 오차는 마지막 10초의 위치 오차이고, 잡음을 바꾼 20번의 중앙값입니다."),
        "gnss": "1초에 한 번 GNSS(Global Navigation Satellite System, 위성 항법 시스템)", "imu": "같은 GNSS + IMU(Inertial Measurement Unit, 관성 측정 장치)", "marks": "표지의 거리와 방향, 약 5 m 틀린 출발", "ranges": "표지의 거리만, 출발 위치 모름",
        "length": "길이", "error": "최대 횡오차", "gap": "여유", "crash": "벽에 부딪힘", "late": "오차", "rate": "조향 속도", "found": "20번 중 {}번 찾음",
        "films": "### CARLA의 도시에서", "films_intro": "같은 기술을 물리 엔진의 차와 도시 도로에서 다시 시험했습니다. 전체 목록과 알게 된 것은 [08장](08_carla/README.md)에 있습니다.",
        "film": ["커브: 02장의 PID와 미끄럼각을 알려 준 PID", "Hybrid A*로 찾은 후진 주차", "안전 필터: 20 m/s에서 나타난 트럭 앞에 서기", "Particle Filter: 도시 어디에 있는지 모르고 출발"],
        "others": "### 그 밖의 주제", "other": ["타이어가 미끄러지면 운동학 모델보다 크게 돈다", "제동거리를 아는 필터만 벽 앞에 선다", "보행자를 기다리고 끼어든 차의 뒤를 따른다", "상대 차의 회전을 알아채고 2초 앞을 예측한다", "운전자의 민첩함이 정체를 만들고 없앤다", "추정부터 조향까지 한 번에"]},
    "en": {
        "title": "## At a Glance", "doc": "Document", "carla": "CARLA",
        "hero": "The full stack driving downtown in CARLA (Car Learning to Act, a driving simulator), 3x speed. No collision and no lane departure in 8 drives. <a href=\"08_carla/07_integration/01_full_stack/README.md\">Details (Korean)</a>",
        "intro": "Within a group, every method solves the **same situation**. The name leads to the derivation and the code; CARLA leads to the same method tested in the simulator's cities (in Korean). [gallery/run.py](gallery/run.py) makes the animations and numbers of the first four groups.",
        "space": ("### Path search: around two walls to the goal", "Same start, goal and car. Light blue is what was searched, dashed is the plan, and the blue line is where the car really went. The car turns red when it touches a wall."),
        "road": ("### Avoidance on a road: three obstacles at 10 m/s", "Light blue shows the candidates. Both methods pass without touching anything."),
        "tracking": ("### Path tracking: a winding road at 10 m/s, starting 1 m off", "Five controllers and three learned policies. The policies only learned on a straight road, so the steering angle a bend needs is added from outside. The error is the RMS (Root Mean Square) lateral error from 3 s after the start. When started 3 m off, only PID loses the road."),
        "localisation": ("### Localization: the same 30 s drive", "The green car is the real position, blue the estimate, and the orange circle what the filter believes. Sensors differ, so compare methods with the same sensor. The error is the position error over the last 10 s, median of 20 noise draws."),
        "gnss": "GNSS (Global Navigation Satellite System) once per second", "imu": "the same GNSS + IMU (Inertial Measurement Unit)", "marks": "range and bearing to landmarks, start about 5 m wrong", "ranges": "ranges only, unknown start",
        "length": "length", "error": "max lateral error", "gap": "clearance", "crash": "hits a wall", "late": "error", "rate": "steering rate", "found": "found in {} of 20",
        "films": "### In the cities of CARLA", "films_intro": "The same methods tested again with a physics-engine car on city roads. [Chapter 08](08_carla/README.md) lists all of them and what changed (in Korean).",
        "film": ["A bend: the PID of chapter 02, and the PID told about the slip angle", "Reverse parking planned by Hybrid A*", "Safety filter: stopping for a truck at 20 m/s", "Particle Filter: starting anywhere in the city"],
        "others": "### Other topics", "other": ["With slipping tires the car turns wider than the kinematic model", "Only the filter that knows the braking distance stops before the wall", "Waits for a pedestrian, then follows the car that cuts in", "Notices that a car turns and predicts 2 s ahead", "How agile drivers are makes or dissolves a jam", "From estimation to steering in one loop"]},
    "ja": {
        "title": "## ひと目で見る", "doc": "文書", "carla": "CARLA",
        "hero": "統合走行スタックが CARLA（Car Learning to Act、自動運転シミュレータ）の市街地を走る様子、3 倍速。8 回走って衝突も車線逸脱もありませんでした。<a href=\"08_carla/07_integration/01_full_stack/README.md\">詳細（韓国語）</a>",
        "intro": "同じグループの手法はすべて**同じ状況**を解きます。名前を押すと数式と実装の文書へ、CARLA を押すと同じ手法をシミュレータの都市で試した文書（韓国語）へ移動します。最初の 4 グループの動画と数値は [gallery/run.py](gallery/run.py) が作ります。",
        "space": ("### 経路探索：2 枚の壁を回って目標まで", "出発点、目標、車はすべて同じです。水色は探索した場所、破線は計画した経路、青線は車が実際に通った跡です。壁に触れると車が赤くなります。"),
        "road": ("### 道路での回避：障害物 3 個、10 m/s", "水色は比較した候補です。どちらの手法もぶつからずに通過します。"),
        "tracking": ("### 経路追従：曲がった道、10 m/s、1 m ずれて出発", "制御器 5 種と学習した方策 3 種です。方策は直線だけで学習したので、カーブに必要な操舵角は外から加えます。誤差は出発 3 秒後からの横方向誤差の RMS（Root Mean Square、二乗平均平方根）です。3 m ずれて出発すると PID だけが道を外れます。"),
        "localisation": ("### 自己位置推定：同じ道を 30 秒走る", "緑の車が実際の位置、青線が推定、橙の円がフィルタの信じる範囲です。センサが異なるので、同じセンサ同士で比べてください。誤差は最後の 10 秒の位置誤差で、雑音を変えた 20 回の中央値です。"),
        "gnss": "1 秒に 1 回の GNSS（Global Navigation Satellite System、衛星測位システム）", "imu": "同じ GNSS + IMU（Inertial Measurement Unit、慣性計測装置）", "marks": "目印までの距離と方位、約 5 m ずれた出発", "ranges": "目印までの距離のみ、出発位置は不明",
        "length": "長さ", "error": "最大横方向誤差", "gap": "余裕", "crash": "壁に衝突", "late": "誤差", "rate": "操舵速度", "found": "20 回中 {} 回発見",
        "films": "### CARLA の都市で", "films_intro": "同じ手法を物理エンジンの車と市街地の道路で再検証しました。全体の一覧とわかったことは [08 章](08_carla/README.md)（韓国語）にあります。",
        "film": ["カーブ：02 章の PID と、すべり角を教えた PID", "Hybrid A* で見つけた後退駐車", "安全フィルタ：20 m/s で現れたトラックの前で止まる", "Particle Filter：都市のどこにいるか知らずに出発"],
        "others": "### その他のトピック", "other": ["タイヤがすべると運動学モデルより大きく回る", "制動距離を知るフィルタだけが壁の前で止まる", "歩行者を待ち、割り込んだ車の後ろにつく", "相手の旋回に気づき 2 秒先を予測する", "運転者の機敏さが渋滞を作り、消す", "推定から操舵までを一つのループで"]},
    "zh": {
        "title": "## 一览", "doc": "文档", "carla": "CARLA",
        "hero": "全栈系统在 CARLA（Car Learning to Act，自动驾驶模拟器）市区行驶，3 倍速。8 次行驶中没有碰撞，也没有偏离车道。<a href=\"08_carla/07_integration/01_full_stack/README.md\">详情（韩文）</a>",
        "intro": "同一组中的所有方法都求解**同样的情形**。点击名称可查看公式推导与实现，点击 CARLA 可查看同一方法在模拟器城市中的实验（韩文）。前四组的动画和数字由 [gallery/run.py](gallery/run.py) 生成。",
        "space": ("### 路径搜索：绕过两堵墙到达目标", "起点、目标和车辆都相同。浅蓝色是搜索过的地方，虚线是规划的路径，蓝线是车辆实际走过的轨迹。车辆碰到墙时会变红。"),
        "road": ("### 道路避障：3 个障碍物，10 m/s", "浅蓝色是参与比较的候选轨迹。两种方法都无碰撞通过。"),
        "tracking": ("### 路径跟踪：弯曲道路，10 m/s，出发时偏离 1 m", "5 种控制器和 3 种学习得到的策略。策略只在直道上学习，因此弯道所需的转向角由外部加入。误差是出发 3 秒之后横向误差的 RMS（Root Mean Square，均方根）。若偏离 3 m 出发，只有 PID 会偏离道路。"),
        "localisation": ("### 定位：同一条路行驶 30 秒", "绿色车辆是真实位置，蓝线是估计，橙色圆是滤波器相信的范围。传感器不同，请在相同传感器之间比较。误差是最后 10 秒的位置误差，取 20 次不同噪声的中位数。"),
        "gnss": "每秒一次的 GNSS（Global Navigation Satellite System，全球导航卫星系统）", "imu": "相同的 GNSS + IMU（Inertial Measurement Unit，惯性测量单元）", "marks": "到路标的距离和方位，起点约有 5 m 误差", "ranges": "只有到路标的距离，起点未知",
        "length": "长度", "error": "最大横向误差", "gap": "余量", "crash": "撞墙", "late": "误差", "rate": "转向速度", "found": "20 次中找到 {} 次",
        "films": "### 在 CARLA 的城市中", "films_intro": "用物理引擎中的车辆和城市道路重新检验同样的方法。完整列表和发现见[第 08 章](08_carla/README.md)（韩文）。",
        "film": ["弯道：第 02 章的 PID 与告知侧偏角后的 PID", "用 Hybrid A* 规划的倒车入库", "安全滤波器：以 20 m/s 行驶时在卡车前停下", "Particle Filter：不知道自己在城市的哪里就出发"],
        "others": "### 其他主题", "other": ["轮胎打滑时，车辆的转弯半径大于运动学模型", "只有知道制动距离的滤波器能在墙前停下", "等待行人，然后跟在插入车辆后面", "察觉对方车辆转弯并预测 2 秒之后", "驾驶员的灵敏程度会制造或消除拥堵", "从估计到转向的完整闭环"]}}


def plain(name):
    return name.replace("*", "&#42;")


def cell(picture, caption, width=50):
    return f'<td width="{width}%" align="center"><img src="{picture}" width="100%"><br>{caption}</td>'


def grid(cells):
    rows = [f"<tr>\n{chr(10).join(cells[i:i + 2])}\n</tr>" for i in range(0, len(cells), 2)]
    return "<table>\n" + "\n".join(rows) + "\n</table>"


def result(group, name, t):
    n = N[group][name]
    if group == "space":
        end = f"<b>{t['crash']}</b>" if n["clearance"] < 0 else f"{t['gap']} {n['clearance']:.2f} m"
        return f"{t['length']} {n['length']:.1f} m · {t['error']} {n['max_error']:.2f} m · {end}"
    if group == "road":
        return f"{t['length']} {n['length']:.1f} m · {t['error']} {100 * n['max_error']:.0f} cm · {t['gap']} {n['clearance']:.2f} m"
    if group == "tracking":
        return f"{t['late']} {100 * n['late_rms']:.1f} cm · {t['rate']} {n['steer_rate']:.1f} deg/s"
    sees = {"kalman": "gnss", "eskf": "imu", "particle": "ranges"}.get(name, "marks")
    found = " · " + t["found"].format(round(20 * n["found"])) if n["found"] < 1 else ""
    return f"{t[sees]}<br>{t['late']} {n['last_10s']:.2f} m{found}"


def page(language):
    t, end = TEXT[language], f"README{LANGUAGES[language]}.md"
    out = [t["title"], "", t["intro"], ""]
    for group, names in N_ORDER.items():
        cells = []
        for name in names:
            title, folder = TOPICS[name]
            links = f'<b><a href="{folder}/{end}">{plain(title)}</a></b> · <a href="08_carla/{folder}/README.md">{t["carla"]}</a>'
            cells.append(cell(f"gallery/results/{name}.gif", f"{links}<br>{result(group, name, t)}"))
        out += [t[group][0], "", t[group][1], "", grid(cells), ""]
    out += [t["films"], "", t["films_intro"], ""]
    out += [grid([cell(f"08_carla/{folder}/results/carla.gif", f'<a href="08_carla/{folder}/README.md">{plain(text)}</a>') for folder, text in zip(FILMS, t["film"])]), ""]
    out += [t["others"], "", grid([cell(f"{folder}/results/animation.gif", f'<b><a href="{folder}/{end}">{title}</a></b><br>{text}')
                                   for (title, folder), text in zip(OTHERS.items(), t["other"])])]
    hero = f'<p align="center">\n<img src="gallery/results/carla_drive.gif" width="720"><br>\n<sub>{t["hero"]}</sub>\n</p>'
    return hero, "\n".join(out)


N_ORDER = {"space": ["astar", "hybrid_astar", "rrt", "rrt_star"], "road": ["lattice", "path_qp"],
           "tracking": ["pid", "pure_pursuit", "stanley", "lqr", "mpc", "dqn", "ppo", "sac"],
           "localisation": ["kalman", "eskf", "ekf", "ukf", "particle"]}

if __name__ == "__main__":
    for language, end in LANGUAGES.items():
        file = ROOT / f"README{end}.md"
        text = file.read_text("utf-8")
        for mark, body in zip(("hero", "gallery"), page(language)):
            pattern = re.compile(f"<!-- {mark}:start -->.*?<!-- {mark}:end -->", re.S)
            assert pattern.search(text), f"{file} has no place for {mark}"
            text = pattern.sub(lambda _: f"<!-- {mark}:start -->\n{body}\n\n<!-- {mark}:end -->", text)
        file.write_text(text, encoding="utf-8", newline="\n")
