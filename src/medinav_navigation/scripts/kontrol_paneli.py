#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MediNav kontrol paneli: robot ve hedef secip gorev gonderme, iptal, canli durum.

RViz'e gerek kalmadan, Gazebo acikken bu pencereden:
  * Robot secilir (robot1 / robot2 / bostaki en yakin robot)
  * Hedef listeden secilir (cift tik veya 'Gonder')
  * Her robotun durumu (nerede, nereye gidiyor, neden bekliyor) canli gorunur
  * 'Iptal' ile robotun gorevi (ve kuyruktaki gorevleri) iptal edilir
  * Koridor ve oda hiz sinirlari ayri ayri ayarlanir (robotlar giderken de uygulanir)

Gorevler filo koordinatorune gider (/fleet/task_request); oda / kapi / koridor mantigi
ve robotlar arasi kacis koordinatorde calisir. Bu yuzden once navigasyon acik olmali:
  roslaunch medinav_gazebo hospital_world.launch
  roslaunch medinav_navigation navigation.launch          (panel otomatik acilir)
Elle acmak icin:
  rosrun medinav_navigation kontrol_paneli.py
"""
import collections
import json
import signal
import sys
import time

import rospy
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QFont
from python_qt_binding.QtWidgets import (QApplication, QCheckBox, QComboBox, QDoubleSpinBox,
                                         QFrame,
                                         QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                                         QListWidget, QListWidgetItem, QMessageBox,
                                         QPlainTextEdit, QPushButton, QScrollArea, QVBoxLayout,
                                         QWidget)
from std_msgs.msg import String

from medinav_navigation.fleet import Hospital

ANY = "__bos__"
DURUM = {"IDLE": ("Boşta", "#607d8b"), "MOVING": ("Gidiyor", "#2e7d32"),
         "WAITING": ("Bekliyor", "#ef6c00"), "ARRIVED": ("Vardı", "#1565c0"),
         "FAILED": ("Başarısız", "#c62828")}
BOLGE = {"oda": "oda", "kapi": "kapı", "koridor": "koridor"}
# Listede gosterim sirasi: once birimler (odalar), sonra koridor noktalari
BIRIMLER = ["hasta_odasi_1", "hasta_odasi_2", "hasta_odasi_3", "hasta_odasi_4",
            "hemsire_istasyonu", "bekleme_salonu", "radyoloji", "acil_triyaj",
            "eczane_depo", "fizik_tedavi", "sarj_yuvasi_1", "sarj_yuvasi_2"]


class Panel(QWidget):
    def __init__(self, robots):
        super(Panel, self).__init__()
        self.hospital = Hospital()
        self.robots = robots
        self.status = None
        self.status_time = 0.0
        self.events = collections.deque()
        self.req_pub = rospy.Publisher("/fleet/task_request", String, queue_size=10)
        self.cancel_pub = rospy.Publisher("/fleet/cancel", String, queue_size=10)
        self.speed_pub = rospy.Publisher("/fleet/speed_limits", String, queue_size=10)
        self.limits_loaded = False
        rospy.Subscriber("/fleet/status", String, self._status_cb, queue_size=1)
        rospy.Subscriber("/fleet/task_events", String, self._event_cb, queue_size=20)
        self._build()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(250)

    # ------------------------------------------------------------- ROS
    def _status_cb(self, msg):
        self.status = json.loads(msg.data)
        self.status_time = time.time()

    def _event_cb(self, msg):
        self.events.append(json.loads(msg.data))

    # ------------------------------------------------------------- arayuz
    def _build(self):
        self.setWindowTitle("MediNav Kontrol Paneli")
        self.setMinimumWidth(480)
        # Kucuk ekranlarda (VM) pencere sigmazsa icerik kaydirilabilir
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        inner = QWidget()
        scroll.setWidget(inner)
        outer.addWidget(scroll)
        root = QVBoxLayout(inner)

        title = QLabel("MediNav – Hasta Taşıma Kontrol Paneli")
        f = QFont()
        f.setPointSize(13)
        f.setBold(True)
        title.setFont(f)
        root.addWidget(title)

        # --- gorev gonderme
        box = QGroupBox("Görev gönder")
        g = QGridLayout(box)
        g.addWidget(QLabel("Robot:"), 0, 0)
        self.robot_combo = QComboBox()
        for r in self.robots:
            self.robot_combo.addItem(r, r)
        self.robot_combo.addItem("Boştaki en yakın robot", ANY)
        g.addWidget(self.robot_combo, 0, 1)
        g.addWidget(QLabel("Hedef:"), 1, 0, Qt.AlignTop)
        self.target_list = QListWidget()
        keys = [k for k in BIRIMLER if k in self.hospital.points]
        keys += sorted(k for k in self.hospital.points if k not in keys)
        for i, k in enumerate(keys):
            if i == len([b for b in BIRIMLER if b in self.hospital.points]):
                sep = QListWidgetItem("── Koridor noktaları ──")
                sep.setFlags(Qt.NoItemFlags)
                self.target_list.addItem(sep)
            item = QListWidgetItem(self.hospital.name(k))
            item.setData(Qt.UserRole, k)
            self.target_list.addItem(item)
        self.target_list.setMinimumHeight(190)
        self.target_list.itemDoubleClicked.connect(lambda _: self._send())
        g.addWidget(self.target_list, 1, 1)
        self.send_btn = QPushButton("Gönder  ▶")
        self.send_btn.setStyleSheet("QPushButton{background:#2e7d32;color:white;font-weight:bold;"
                                    "padding:6px;}")
        self.send_btn.clicked.connect(self._send)
        g.addWidget(self.send_btn, 2, 1)
        root.addWidget(box)

        # --- robot durumlari
        box = QGroupBox("Robotlar")
        v = QVBoxLayout(box)
        self.rows = {}
        for r in self.robots:
            fr = QFrame()
            fr.setFrameShape(QFrame.StyledPanel)
            h = QHBoxLayout(fr)
            name = QLabel("<b>%s</b>" % r)
            name.setMinimumWidth(55)
            badge = QLabel("-")
            badge.setAlignment(Qt.AlignCenter)
            badge.setMinimumWidth(80)
            info = QLabel("-")
            info.setWordWrap(True)
            btn = QPushButton("İptal")
            btn.clicked.connect(lambda _=False, rr=r: self._cancel(rr))
            h.addWidget(name)
            h.addWidget(badge)
            h.addWidget(info, 1)
            h.addWidget(btn)
            v.addWidget(fr)
            self.rows[r] = (badge, info)
        self.queue_label = QLabel("")
        self.queue_label.setWordWrap(True)
        v.addWidget(self.queue_label)
        stop_all = QPushButton("■  Hepsini durdur")
        stop_all.setStyleSheet("QPushButton{background:#c62828;color:white;font-weight:bold;"
                               "padding:4px;}")
        stop_all.clicked.connect(lambda: self._cancel("all"))
        v.addWidget(stop_all)
        root.addWidget(box)

        # --- hiz ayari
        box = QGroupBox("Hız ayarı")
        g = QGridLayout(box)
        self.speed_boxes = {}
        for row, (key, text, default) in enumerate((("koridor", "Koridor hızı:", 0.40),
                                                    ("oda", "Oda / kapı hızı:", 0.20))):
            sb = QDoubleSpinBox()
            sb.setRange(0.05, 0.80)
            sb.setSingleStep(0.05)
            sb.setDecimals(2)
            sb.setSuffix(" m/s")
            sb.setValue(default)
            g.addWidget(QLabel(text), row, 0)
            g.addWidget(sb, row, 1)
            self.speed_boxes[key] = sb
        apply_btn = QPushButton("Uygula")
        apply_btn.clicked.connect(self._apply_speed)
        g.addWidget(apply_btn, 0, 2, 2, 1)
        note = QLabel("<small>Gerçek TurtleBot3 Waffle en fazla 0.26 m/s gidebilir.</small>")
        g.addWidget(note, 2, 0, 1, 3)
        root.addWidget(box)

        # --- olaylar
        box = QGroupBox("Olaylar")
        v = QVBoxLayout(box)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(200)
        self.log.setMinimumHeight(80)
        v.addWidget(self.log)
        root.addWidget(box)

        self.on_top = QCheckBox("Pencereyi Gazebo'nun üstünde tut")
        self.on_top.toggled.connect(self._toggle_on_top)
        root.addWidget(self.on_top)
        self.conn = QLabel("")
        root.addWidget(self.conn)

    def _toggle_on_top(self, on):
        self.setWindowFlag(Qt.WindowStaysOnTopHint, on)
        self.show()

    # ------------------------------------------------------------- eylemler
    def _robot_state(self, name):
        if not self.status:
            return None
        for st in self.status.get("robots", []):
            if st["robot"] == name:
                return st
        return None

    def _send(self):
        item = self.target_list.currentItem()
        key = item.data(Qt.UserRole) if item else None
        if not key:
            QMessageBox.information(self, "MediNav", "Önce listeden bir hedef seçin.")
            return
        robot = self.robot_combo.currentData()
        robot_arg = robot
        st = self._robot_state(robot) if robot != ANY else None
        if st and st["state"] in ("MOVING", "WAITING"):
            ans = QMessageBox.question(
                self, "MediNav",
                "%s şu an görevde (%s).\n\nEvet: mevcut görevi iptal et ve hemen yeni hedefe git\n"
                "Hayır: yeni görevi sıraya ekle (mevcut görev bitince)" % (
                    robot, self.hospital.name(st.get("goal_name") or "")),
                QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel)
            if ans == QMessageBox.Cancel:
                return
            if ans == QMessageBox.Yes:
                robot_arg = robot + " --simdi"
        data = key if robot == ANY else "%s %s" % (robot_arg, key)
        self.req_pub.publish(String(data))
        self._log("Gönderildi: %s → %s" % ("boştaki robot" if robot == ANY else robot,
                                           self.hospital.name(key)))

    def _apply_speed(self):
        corridor = self.speed_boxes["koridor"].value()
        room = self.speed_boxes["oda"].value()
        self.speed_pub.publish(String(json.dumps({"koridor": corridor, "oda": room})))
        self._log("Hız ayarı gönderildi: koridor %.2f m/s, oda %.2f m/s" % (corridor, room))

    def _cancel(self, robot):
        self.cancel_pub.publish(String(robot))
        self._log("İptal istendi: %s" % ("tüm robotlar" if robot == "all" else robot))

    def _log(self, text):
        self.log.appendPlainText("[%s] %s" % (time.strftime("%H:%M:%S"), text))

    # ------------------------------------------------------------- yenileme
    def _where(self, st):
        if st.get("x") is None:
            return "konum yok"
        room = st.get("room")
        if room:
            return self.hospital.name(room)
        return BOLGE.get(st.get("zone"), "koridor").capitalize()

    def _refresh(self):
        while self.events:
            ev = self.events.popleft()
            task = " → ".join(self.hospital.name(k) for k in ev.get("task", []))
            r = ev.get("robot") or "boştaki robot"
            text = {
                "queued": "Sıraya alındı: %s (%s)" % (task, r),
                "assigned": "%s görevi aldı: %s" % (r, task),
                "done": "%s hedefe vardı: %s" % (r, task),
                "failed": "%s görevi tamamlayamadı: %s" % (r, task),
                "cancelled": "%s görevi iptal edildi: %s" % (r, task),
                "cancel": "%s iptal edildi (%d sıradaki görev silindi)" % (r, ev.get("dropped", 0)),
                "rejected": "Geçersiz görev: %s" % ", ".join(ev.get("bad", [])),
                "speed": "Hız sınırları uygulandı: koridor %.2f m/s, oda %.2f m/s" % (
                    ev.get("koridor", 0), ev.get("oda", 0)),
            }.get(ev.get("event"), str(ev))
            self._log(text)

        alive = self.status is not None and time.time() - self.status_time < 3.0
        if alive and not self.limits_loaded and self.status.get("limits"):
            # Acilista kutulara koordinatorun gecerli degerleri yazilir
            for key, sb in self.speed_boxes.items():
                sb.setValue(self.status["limits"].get(key, sb.value()))
            self.limits_loaded = True
        self.send_btn.setEnabled(alive)
        if not alive:
            self.conn.setText("<span style='color:#c62828'>Filo koordinatörüne ulaşılamıyor – "
                              "navigation.launch açık mı?</span>")
        else:
            self.conn.setText("<span style='color:#2e7d32'>Bağlı</span>")
        for r, (badge, info) in self.rows.items():
            st = self._robot_state(r) if alive else None
            if st is None:
                badge.setText("-")
                badge.setStyleSheet("")
                info.setText("bilgi yok")
                continue
            label, color = DURUM.get(st["state"], (st["state"], "#607d8b"))
            badge.setText(label)
            badge.setStyleSheet("QLabel{background:%s;color:white;border-radius:4px;padding:3px;}"
                                % color)
            parts = ["Konum: <b>%s</b>" % self._where(st)]
            if st.get("goal_name"):
                parts.append("Hedef: <b>%s</b>" % self.hospital.name(st["goal_name"]))
            if st.get("leg"):
                parts.append("Adım: %s" % st["leg"])
            if st.get("reason"):
                parts.append("<span style='color:#ef6c00'>%s</span>" % st["reason"])
            if st.get("speed"):
                parts.append("Hız sınırı: %.2f m/s" % st["speed"])
            info.setText("<br>".join(parts))
        q = self.status.get("queue", []) if alive else []
        self.queue_label.setText(
            "Sıradaki görevler: " + "; ".join(
                "%s (%s)" % (" → ".join(self.hospital.name(k) for k in t["task"]),
                             t["robot"] or "boştaki robot") for t in q) if q else "")


def main():
    rospy.init_node("kontrol_paneli", anonymous=True, disable_signals=True)
    robots = rospy.get_param("~robots", ["robot1", "robot2"])
    signal.signal(signal.SIGINT, signal.SIG_DFL)      # Ctrl+C pencereyi kapatir
    app = QApplication(sys.argv)
    w = Panel(robots)
    screen = app.primaryScreen().availableGeometry()
    w.resize(520, min(980, screen.height() - 60))
    w.show()
    code = app.exec_()
    rospy.signal_shutdown("panel kapandi")
    sys.exit(code)


if __name__ == "__main__":
    main()
