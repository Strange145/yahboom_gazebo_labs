---
title: ЛР1 - ROS 2 и цифровой двойник
aliases:
  - ЛР1
  - ROS 2 и Gazebo
номер: 1
курс: Интеллектуальная робототехника
статус: рабочая методичка
теги:
  - лабораторные
  - ros2
  - gazebo
---

# ЛР1. Знакомство с ROS 2 и цифровым двойником робота Yahboom

Предыдущая работа: нет. Следующая: [[ЛР2 — Компьютерное зрение и YOLO]].

## 1. Цель работы

Освоить базовые понятия и инструменты ROS 2, запустить робота Yahboom в симуляторе Gazebo и написать первый узел, который останавливает робота перед препятствием по данным лидара.

После выполнения работы студент должен уметь:

- запускать симуляцию через Makefile проекта;
- находить узлы и топики, узнавать типы сообщений и частоту публикации;
- читать данные лидара, камеры, одометрии и IMU;
- управлять роботом через топик `/cmd_vel`;
- смотреть датчики и системы координат в RViz2;
- создавать пакет ROS 2 с собственным узлом.

## 2. Основные теоретические сведения

### 2.1. ROS 2

ROS 2 (Robot Operating System 2) - открытый набор библиотек и инструментов для программ управления роботами. Несмотря на название, это не операционная система: ROS 2 работает поверх Linux и передаёт данные между частями системы, даже если они написаны на разных языках и работают на разных компьютерах.

Основные понятия:

- **Узел (node)** - отдельная программа, решающая одну задачу: драйвер лидара, детектор, регулятор. Обычно это файл `.py` или `.cpp`.
- **Топик (topic)** - именованный канал, по которому узлы обмениваются сообщениями по схеме «издатель - подписчик» (publisher - subscriber). Издатель не знает, кто его слушает; подписчиков может быть сколько угодно. Обмен асинхронный: каждый пишет и читает в своём темпе.
- **Сообщение (message)** - данные заданного типа, например `sensor_msgs/msg/LaserScan`. Издатель и подписчик топика должны использовать один тип.
- **Сервис (service)** - запрос с ответом: клиент ждёт результат. Подходит для коротких операций («переставь робота», «сохрани карту»).
- **Действие (action)** - долгая задача с промежуточной обратной связью и возможностью отмены («доедь до точки»).
- **Параметр (parameter)** - настройка узла (скорость, порог), которую задают при запуске и можно менять во время работы без пересборки.

Обмен данными в ROS 2 построен на стандарте DDS: узлы сами находят друг друга в сети, центрального сервера нет.

```mermaid
flowchart LR
  Lidar["узел: драйвер лидара"] -- "/scan (LaserScan)" --> Safety["узел: остановка"]
  Safety -- "/cmd_vel (Twist)" --> Base["узел: привод робота"]
  Teleop["узел: клавиатура"] -- "/cmd_vel (Twist)" --> Base
```

### 2.2. Gazebo и цифровой двойник

Gazebo - симулятор роботов с физикой и моделями датчиков. Модель робота Yahboom в нём - **цифровой двойник**: она публикует те же топики, что и настоящий робот (`/scan`, `/image_raw`, `/odom_raw`, `/imu`), и принимает те же команды (`/cmd_vel`). Поэтому узел, отлаженный в симуляции, можно без изменений перенести на реального робота.

Сцена `smart_city.world` - модель учебного полигона: дорога с разметкой, знаки, светофоры, пешеходы и здания.

### 2.3. Инструменты

- **RViz2** - визуализатор: показывает модель робота, лучи лидара, изображение с камеры, системы координат. Сам ничего не моделирует, только подписывается на топики.
- **rqt_graph** - рисует граф системы: узлы (овалы), топики (прямоугольники) и стрелки от издателей к подписчикам.
- **ros2 CLI** - команды терминала: `ros2 node`, `ros2 topic`, `ros2 param`, `ros2 run`, `ros2 launch`.

### 2.4. Системы координат и TF2

У каждого датчика своя система координат (frame): лидар измеряет расстояния относительно себя, камера - относительно себя. Библиотека **TF2** хранит связи между системами координат и пересчитывает данные из одной в другую.

- **Статические** связи не меняются: где на корпусе закреплены лидар, камера, IMU. Их публикует `robot_state_publisher` по описанию робота (URDF).
- **Динамические** связи меняются со временем: положение робота `odom → base_footprint` публикует плагин привода по одометрии.

Дерево систем координат робота:

```text
odom
└─ base_footprint
   └─ base_link
      ├─ radar_Link                           лидар
      ├─ imu_Link                             IMU
      ├─ camera_mast → camera_link            камера (light)
      ├─ jq1_Link → jq2_Link → camera_link    подвес и камера (detailed)
      └─ yh_Link, yq_Link, zh_Link, zq_Link   колёса (detailed)
```

![TF-дерево detailed-модели: камера закреплена через два звена подвеса](attachments/lr1/tf-tree.png)

### 2.5. Лидар и сообщение LaserScan

Лидар вращается и измеряет расстояния до препятствий по кругу. Одно сообщение `LaserScan` - один оборот:

| Поле | Смысл |
|---|---|
| `ranges[]` | дальности по лучам, м |
| `angle_min`, `angle_max` | углы первого и последнего луча, рад |
| `angle_increment` | шаг между лучами, рад |
| `range_min`, `range_max` | допустимый диапазон дальностей, м |

Угол луча с номером $i$:

$$\theta_i = \theta_{min} + i \cdot \Delta\theta.$$

Угол 0 - прямо по ходу робота, положительные углы - влево (против часовой стрелки). Значения `inf` (нет отражения) и `NaN`, а также дальности вне `range_min..range_max` надо отбрасывать.

### 2.6. Команда движения Twist

Робот управляется сообщением `geometry_msgs/msg/Twist` в топике `/cmd_vel`:

- `linear.x` - скорость вперёд, м/с (отрицательная - назад);
- `angular.z` - скорость поворота, рад/с (положительная - влево).

Остальные поля для колёсного робота на плоскости не используются. Робот выполняет последнюю полученную команду, поэтому в конце работы узел должен отправить нулевую скорость. Если два узла одновременно публикуют в `/cmd_vel`, они «перебивают» друг друга.

### 2.7. Как устроен узел на Python

В библиотеке `rclpy` узел - это класс-наследник `Node`:

- в конструкторе создаются подписчики (`create_subscription`), издатели (`create_publisher`), таймеры (`create_timer`) и параметры (`declare_parameter`);
- при приходе сообщения вызывается функция-обработчик (callback);
- `rclpy.spin(node)` запускает бесконечный цикл ожидания сообщений.

## 3. Оборудование и программное обеспечение

Используются Docker-контейнер проекта с ROS 2 Humble, Gazebo Classic, RViz2 и сценой `smart_city.world`. Есть две модели робота:

| Модель | Состав | Команда запуска |
|---|---|---|
| `light` | упрощённый корпус, лидар, IMU, неподвижная камера на стойке | `make run-light` |
| `detailed` | полная модель Yahboom, камера на подвесе с двумя сервоприводами | `make run` |

Light-модель нагружает компьютер заметно меньше; в ЛР1 рекомендуется она. Подвес (п. 4.4) есть только в detailed-модели.

Основные интерфейсы робота:

| Интерфейс | Тип | Назначение |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | команды скорости |
| `/odom_raw` | `nav_msgs/msg/Odometry` | положение и скорость по одометрии |
| `/scan` | `sensor_msgs/msg/LaserScan` | лидар: 360 лучей, 10 Гц, до 12 м |
| `/imu` | `sensor_msgs/msg/Imu` | ускорения и угловые скорости |
| `/image_raw` | `sensor_msgs/msg/Image` | камера, 320×240 |
| `/camera_info` | `sensor_msgs/msg/CameraInfo` | параметры камеры |
| `/battery` | `std_msgs/msg/Float32` | напряжение батареи |
| `/servo_s1`, `/servo_s2` | `std_msgs/msg/Int32` | углы сервоприводов подвеса |
| `/beep` | `std_msgs/msg/UInt16` | звуковой сигнал |

Схема стенда:

```mermaid
flowchart LR
    Host["Docker на компьютере"] --> Gazebo["Gazebo: Smart City"]
    Gazebo --> Robot["Модель Yahboom"]
    Robot --> Scan["/scan"]
    Robot --> Odom["/odom_raw"]
    Robot --> Imu["/imu"]
    Robot --> Camera["/image_raw"]
    Scan --> ROS["узлы ROS 2"]
    Odom --> ROS
    Imu --> ROS
    Camera --> ROS
    ROS --> Rviz["RViz2"]
    ROS --> Graph["rqt_graph"]
    Teleop["клавиатура"] --> Cmd["/cmd_vel"]
    ROS --> Cmd
    Cmd --> Gazebo
```

## 4. Порядок выполнения работы

### 4.1. Запуск проекта

Клонируйте репозиторий (ветка `optimized`) и перейдите в директорию проекта:

```bash
git clone -b optimized https://github.com/Strange145/yahboom_gazebo/
cd yahboom_gazebo
```

На Windows все команды выполняются в терминале Ubuntu (WSL2) из домашней папки `~/`, при запущенном Docker Desktop. Подробнее в README проекта.

> [!note] Работа в аудитории
> Запустите виртуальную машину embedded-dev - проект в ней уже собран, и можно сразу открыть <http://localhost:6080/vnc.html>. В терминале выполните:
> ```bash
> cd ~/
> ros-env
> cd yahboom_gazebo
> ```

Запустите контейнер и соберите пакеты:

```bash
make up
make build
```

`make up` сам выбирает профиль под ваш компьютер (Mac, ПК с NVIDIA, ПК со встроенной графикой или любой другой); выбранный профиль показывает `make profile`. При первом запуске образ собирается несколько минут. Образ занимает около 9 ГБ, требования к диску Docker Desktop указаны в README. Если `make build` завершился с ошибкой, сначала исправьте её.

Запустите симуляцию с light-моделью:

```bash
make run-light
```

Где появятся окна:

- Mac и профиль `amd64` - рабочий стол контейнера в браузере: <http://localhost:8080/vnc.html>;
- профили `igpu` и `nvidia` - окна Gazebo и RViz2 открываются прямо на рабочем столе Linux.

Если компьютер слабый, запустите симуляцию без окна Gazebo: `make run-headless-light`.

Откройте второй терминал контейнера и проверьте основные интерфейсы:

```bash
make shell
ros2 run yahboomcar_gazebo test_sim_topics.py
```

Скрипт проверит наличие топиков, камеру и одометрию и пошлёт короткие тестовые команды: робот проедет вперёд около 0,3 м. В light-модели нет подвеса камеры, поэтому проверка `/joint_states` пропускается (`SKIP`), и итог - 15 из 15.

### 4.2. Узлы, топики и граф

Посмотрите, какие узлы и топики есть в системе:

```bash
ros2 node list
ros2 topic list
```

Узнайте тип и частоту топика:

```bash
ros2 topic info /scan
ros2 topic hz /scan
```

Посмотрите отдельные сообщения:

```bash
ros2 topic echo /battery --once
ros2 topic echo /odom_raw --once
ros2 topic echo /camera_info --once
ros2 topic echo /scan --once --field angle_min
```

Заполните таблицу 1:

| Топик | Тип сообщения | Частота, Гц | Издатель (узел) |
|---|---|---|---|
| `/scan` | | | |
| `/image_raw` | | | |
| `/odom_raw` | | | |
| `/imu` | | | |
| `/battery` | | | |

Издателя топика показывает `ros2 topic info -v <топик>`.

Постройте граф системы:

```bash
ros2 run rqt_graph rqt_graph
```

В выпадающем списке слева вверху выберите `Nodes/Topics (active)` и нажмите кнопку обновления. На графе должны быть видны узлы `/gazebo`, `/planar_move`, `/robot_state_publisher` и топики `/scan`, `/cmd_vel`. Сохраните граф ещё раз, когда запустите свой узел из п. 4.6: он встанет между `/scan` и `/cmd_vel`.

![Граф в режиме Nodes/Topics (active) с запущенным узлом остановки из п. 4.6](attachments/lr1/rqt_graph.png)

### 4.3. Ручное управление

Запустите управление с клавиатуры в отдельном терминале:

```bash
make teleop
```

Проедьте вперёд, повернитесь и остановитесь (клавиша `k`); подсказка по клавишам выводится в терминале. Посмотрите, что публикуется в `/cmd_vel`, пока вы нажимаете клавиши:

```bash
ros2 topic echo /cmd_vel
```

Сравните положение робота по одометрии до и после поездки:

```bash
ros2 topic echo /odom_raw --once --field pose.pose.position
```

Команду можно отправить и без teleop - робот будет ехать по кругу, пока не придёт новая команда:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.5}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Вторая команда (все поля нулевые) останавливает робота. Закройте teleop перед следующими пунктами.

### 4.4. Подвес камеры (только detailed-модель)

Если вы запустили `make run`, поверните камеру. Угол задаётся от 0 до 180°, 90 - прямо:

```bash
ros2 topic pub --once /servo_s1 std_msgs/msg/Int32 "{data: 45}"
ros2 topic pub --once /servo_s1 std_msgs/msg/Int32 "{data: 90}"
```

В light-модели камера неподвижна, этот пункт пропускается.

### 4.5. RViz2 и камера

Запустите RViz2:

```bash
rviz2 --ros-args -p use_sim_time:=true
```

В `Global Options` установите `Fixed Frame: odom` и добавьте отображения (`Add`):

- `RobotModel` (Description Topic: `/robot_description`);
- `TF`;
- `LaserScan`, топик `/scan` (в `Topic → Reliability Policy` выберите `Best Effort`);
- `Image`, топик `/image_raw`.

Проверьте, что точки лидара ложатся на стены и знаки вокруг робота, и что при движении робота они остаются на месте в системе `odom`.

![RViz2: модель робота, TF и лучи лидара](attachments/lr1/rviz-launch.png)

Изображение камеры можно открыть и отдельным окном:

```bash
make view VIEW_TOPIC=/image_raw
```

Камера смотрит немного вниз: в кадр попадают разметка перед роботом и знаки вдоль дороги. Эти данные понадобятся в ЛР2 и ЛР3.

![Вид с камеры робота в начале трассы](attachments/lr1/camera_light.png)

Постройте дерево систем координат - в текущей папке появится файл `frames_<дата>_<время>.pdf` (в журнале команда пишет «frames.pdf», но имя файла содержит дату):

```bash
ros2 run tf2_tools view_frames
```

### 4.6. Узел остановки перед препятствием

Создайте пакет в рабочем пространстве:

```bash
cd /ros2_ws/sim_ws/src
ros2 pkg create --build-type ament_python yahboom_basics \
  --dependencies rclpy geometry_msgs sensor_msgs
```

> [!note] Работа в аудитории
> На компьютерах аудитории путь к рабочему пространству - `~/yahboom_gazebo/workspaces/sim_ws/src`.

Папка `workspaces/sim_ws` примонтирована в контейнер, поэтому файлы можно редактировать на компьютере в любом редакторе.

На Linux и Windows (WSL2) файлы, созданные в контейнере, могут принадлежать пользователю `root`. Если редактор не сохраняет их, выполните на компьютере в папке проекта команду ниже. Повторите её, когда скопируете заготовки в следующих работах.

```bash
sudo chown -R $USER workspaces/sim_ws/src/yahboom_basics
```

Скопируйте заготовку `lidar_safety_node.py` из [приложения](#Приложения) в `yahboom_basics/yahboom_basics/` и допишите обработчик `scan_callback`:

1. Для каждого луча вычислите угол $\theta_i$ (п. 2.5).
2. Оставьте лучи переднего сектора $|\theta_i| \le$ `sector_angle_deg`.
3. Отбросьте `NaN`, `inf` и значения вне `range_min..range_max`.
4. Найдите минимальную дальность $d_{min}$ в секторе.
5. Если $d_{min} >$ `stop_distance` - ехать вперёд со скоростью `forward_speed`, иначе - стоять.
6. Выводите $d_{min}$ и решение в лог.

Зарегистрируйте узел в `setup.py`:

```python
entry_points={
    'console_scripts': [
        'lidar_safety_node = yahboom_basics.lidar_safety_node:main',
    ],
},
```

Соберите пакет:

```bash
cd /ros2_ws/sim_ws
colcon build --packages-select yahboom_basics
source install/setup.bash
```

Поставьте робота перед стеной или знаком (teleop) и запустите узел:

```bash
ros2 run yahboom_basics lidar_safety_node --ros-args -p stop_distance:=0.45 -p use_sim_time:=true
```

Робот должен доехать до препятствия и остановиться. Измерьте фактическое расстояние остановки по `/scan` и сравните с порогом. Посмотрите параметры работающего узла:

```bash
ros2 param list /safety_stop_node
ros2 param get /safety_stop_node stop_distance
```

Остановите узел `Ctrl+C` - он должен сам отправить нулевую скорость. Если робот продолжает ехать:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

## 5. Индивидуальное задание

Варианты близки по сложности. Отличаются алгоритм поведения, сектор лидара и параметры.

| № | Алгоритм поведения | Сектор лидара | Пороги | Скорости |
|:--|:--|:--|:--|:--|
| 1 | Двухступенчатое торможение | $\pm 20^\circ$ спереди | замедление 1,20 м; остановка 0,50 м | 0,30 м/с; замедленная 0,10 м/с |
| 2 | Остановка и поворот на месте до свободного направления | $\pm 25^\circ$ спереди | срабатывание 0,70 м | 0,25 м/с; поворот 0,60 рад/с |
| 3 | Объезд в сторону, где свободнее | слева $0 \dots +30^\circ$, справа $-30^\circ \dots 0$ | обнаружение 0,80 м | 0,20 м/с; поворот ±0,50 рад/с |
| 4 | Движение вдоль правой стены | справа $-100^\circ \dots -80^\circ$, спереди $\pm 15^\circ$ | до стены $0{,}60 \pm 0{,}10$ м; стоп спереди 0,45 м | 0,22 м/с; поворот $K_p e$, не более 0,50 рад/с |
| 5 | Проезд заданной дистанции по одометрии с защитой по лидару | спереди $\pm 15^\circ$ + `/odom_raw` | путь 3,00 м; стоп 0,55 м | 0,25 м/с |
| 6 | Парковочный датчик: чем ближе препятствие, тем чаще сигнал `/beep` | $\pm 20^\circ$ спереди | сигнал с 1,50 м: пауза от 1,0 до 0,2 с; остановка 0,50 м, снова ехать с 0,60 м | 0,20 м/с |
| 7 | Задний ход от препятствия | $\pm 20^\circ$ спереди, $\pm 20^\circ$ сзади | отъезд, если спереди < 0,40 м и сзади > 0,50 м | 0,20 м/с; назад −0,10 м/с |

Во всех вариантах узел должен:

1. Быть исполняемым скриптом пакета `ament_python`.
2. Принимать пороги и скорости как ROS-параметры.
3. Работать с `use_sim_time:=true`.
4. Выводить состояние и показания датчиков через `get_logger().info(...)` / `warn(...)`.
5. Отправлять нулевую скорость при завершении (`Ctrl+C`).

## 6. Требования к отчёту

Оформление: [[Шаблон отчёта]]. Нужно включить:

- титульный лист и цель работы;
- заполненную таблицу 1;
- дерево систем координат (PDF от `view_frames`) и граф `rqt_graph`;
- скриншоты Gazebo и RViz2 во время работы вашего узла;
- листинг `lidar_safety_node.py` и фрагмент лога с расстоянием остановки;
- выводы и ответы на контрольные вопросы.

## 7. Контрольные вопросы

1. Чем топик отличается от сервиса и действия? Приведите пример каждого для робота Yahboom.
2. Как связаны издатель, подписчик и тип сообщения? Что будет, если типы не совпадают?
3. Какие поля `Twist` используются для колёсного робота и почему остальные не нужны?
4. Что содержит `LaserScan`? Как найти номер луча, смотрящего прямо вперёд?
5. Зачем нужен TF2? Какие связи в дереве статические, а какие динамические?
6. Почему при обработке лидара нужно отбрасывать `NaN`, `inf` и значения вне `range_min..range_max`?
7. Что произойдёт, если teleop и ваш узел одновременно публикуют в `/cmd_vel`?
8. Зачем узлу параметр `use_sim_time` при работе с симулятором?

## 8. Краткий список команд

```bash
# На компьютере, в папке проекта
make up                 # запуск контейнера
make build              # сборка пакетов sim_ws
make run-light          # симуляция с light-моделью (make run - detailed)
make shell              # терминал внутри контейнера
make teleop             # управление с клавиатуры
make view               # просмотр изображения (VIEW_TOPIC=/image_raw)

# Внутри контейнера
ros2 node list                          # узлы
ros2 topic list                         # топики
ros2 topic info -v /scan                # тип, издатели и подписчики
ros2 topic hz /scan                     # частота
ros2 topic echo /odom_raw --once        # одно сообщение
ros2 param list                         # параметры узлов
ros2 run tf2_tools view_frames          # дерево TF
rviz2 --ros-args -p use_sim_time:=true  # RViz2
```

Связанные заметки: [[Лабораторные работы]], [[ЛР2 — Компьютерное зрение и YOLO]].

## Источники для подготовки

- [ROS 2 Humble: официальные руководства](https://docs.ros.org/en/humble/Tutorials.html) - узлы, топики, параметры, launch, rqt.
- [ROS 2 Humble: создание пакета](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html) и [издатель и подписчик на Python](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html).
- [ROS 2 Humble: концепции (TF2, QoS, время)](https://docs.ros.org/en/humble/Concepts.html).
- [TurtleBot3 e-Manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/) - учебный робот на ROS 2, похожий по устройству на Yahboom.
- [Gazebo Classic и ROS 2: плагины датчиков](https://github.com/ros-simulation/gazebo_ros_pkgs).
- [Robotics Backend: практические уроки ROS 2](https://roboticsbackend.com/).

## Приложения

`lidar_safety_node.py`
```python
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class SafetyStopNode(Node):
    def __init__(self):
        super().__init__('safety_stop_node')

        # 1. Объявление ROS-параметров (позволяет задавать их через --ros-args -p)
        self.declare_parameter('stop_distance', 0.45)
        self.declare_parameter('forward_speed', 0.20)
        self.declare_parameter('sector_angle_deg', 20.0)

        # Чтение значений параметров
        self.stop_distance = self.get_parameter('stop_distance').value
        self.forward_speed = self.get_parameter('forward_speed').value
        self.sector_rad = math.radians(self.get_parameter('sector_angle_deg').value)

        # 2. Подписка на лидар (best effort: подходит к любому драйверу) и публикация команд скорости
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ПРИМЕЧАНИЕ: для индивидуального задания добавьте сюда нужные
        # publisher'ы или subscriber'ы (например, для /beep, /servo_s1 или /odom_raw)

        self.get_logger().info(
            f'Узел Safety Stop запущен. Порог: {self.stop_distance} м, '
            f'скорость: {self.forward_speed} м/с, сектор: ±{math.degrees(self.sector_rad):.0f}°'
        )

    def scan_callback(self, msg: LaserScan):
        # Доступные поля сообщения LaserScan:
        # msg.ranges          - список дальностей до препятствий (м)
        # msg.angle_min       - начальный угол сканирования (рад)
        # msg.angle_increment - угловой шаг между соседними лучами (рад)
        # msg.range_min       - минимальная корректная дальность лидара (м)
        # msg.range_max       - максимальная корректная дальность лидара (м)

        cmd = Twist()

        # =====================================================================
        # ВАШ КОД ЗДЕСЬ
        # 1. Пройдите по массиву msg.ranges и вычислите угол каждого луча:
        #    angle = msg.angle_min + i * msg.angle_increment
        #    (При необходимости приведите угол к диапазону [-pi, pi] через math.atan2).
        # 2. Отберите лучи, попадающие в передний сектор [-self.sector_rad, +self.sector_rad].
        # 3. Отфильтруйте некорректные значения (NaN, inf и выходящие за [range_min, range_max]).
        # 4. Найдите минимальную дистанцию до препятствия в выбранном секторе.
        # 5. Сформируйте команду движения (cmd.linear.x) и выведите статус в лог
        #    через self.get_logger().info(...) или self.get_logger().warn(...).
        # 6. Реализуйте логику вашего индивидуального варианта (раздел 5).
        # =====================================================================

        self.cmd_pub.publish(cmd)


def main(args=None):
    # NO: по Ctrl+C узел успеет отправить нулевую скорость
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = SafetyStopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Остановка узла по Ctrl+C. Отправка нулевой скорости...')
        node.cmd_pub.publish(Twist())
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
```

