# Обследование ЛЭП на Клевер 5

Запустить виртуальную машину. Если она уже была запущена, перезапустить (`sudo reboot`), чтобы не осталось процессов прошлого запуска симулятора.


## Результат в видео

[видео полёта](https://disk.yandex.ru/i/Yg_VYIfTIuHa_A)

[нарезка мыла](https://disk.yandex.ru/i/w5n9qXGCD44J9g)


## Установка

```
git clone https://github.com/KharlovKirill/NTO_lr.git ~/clover2-dev/otvet
```

## Настройка симулятора и генерация мира

```
cd ~/clover2-dev
source install/setup.bash
bash otvet/setup.sh 42
```


## Запуск

Запустить 3 терминала.

Первый:

```
cd ~/clover2-dev
source install/setup.bash
ros2 launch otvet/lep.launch.py
```

Второй:

```
cd ~/clover2-dev
source install/setup.bash
python3 otvet/node.py
```

Третий:

```
cd ~/clover2-dev
source install/setup.bash
ros2 topic echo /insulators
```

## Как читать ответы из топика `/insulators`

```
data: '{"tower_id": 1, "x": 1.851, "y": 5.153, "face": [-0.934, -0.357], "number": 1, "color": "red", "state": "дефект"}'
```

| Поле | Значение |
|---|---|
| `tower_id` | номер опоры в миссии |
| `x`, `y` | координаты центра основания опоры в `aruco_map` |
| `face` | направление лицевой стороны (синей таблички) |
| `number` | номер висюльки при взгляде на лицевую сторону: 1 верхний правый, 2 верхний левый, 3 нижний левый, 4 нижний правый |
| `color` | `black`, `brown` или `red` |
| `state` | `исправен` (чёрный), `износ` (коричневый) или `дефект` (красный) |


Ход миссии публикуется в `/insulators/status`
