#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MediNav deney betigi: Gazebo'da tekrarlanabilir navigasyon testleri kosar, sonuclari CSV'ye yazar.

Olculenler (yer gercegi = Gazebo /gazebo/get_model_state, tahmin = TF map -> <r>/base_footprint):
  * basari, sure (sim. zamani), alinan yol, kus ucusu mesafe, yol verimliligi
  * hedefte son konum ve yon hatasi
  * AMCL konum hatasi (ortalama / en buyuk / RMS) ve yon hatasi
  * konfor: en buyuk ve RMS dogrusal ivme, RMS sarsinti (jerk), en yuksek hiz
  * global planlayici islem suresi (make_plan servis cagrisi, ms)
  * filo senaryolarinda: robotlar arasi en kucuk mesafe (merkez ve ayak izi), bekleme ve
    cekilme sayisi, temas (ayak izleri ust uste geldiyse)

Senaryolar:
  tek  : robot1, 10 hastane birimini sirayla dolasir (her bacak ayri olculur).
         Temiz sonuc icin ikinci robot ve yuruyen insanlar olmadan acin
         (robot2:=false humans:=false).
  filo : iki robot ayni anda karsilasir. Her deneme oncesi robotlar baslangica tasinir:
           karsi_karsiya : ana koridorda kavsak_bati <-> kavsak_dogu (yer degistirme)
           kesisen       : bati_kanat_kuzey -> dogu_kanat_guney ve dogu_kanat_kuzey -> bati_kanat_guney
           kapi          : hasta_odasi_3 <-> koridor_merkez (ayni kapidan ters yonde gecis)

Kullanim (once simulasyon ve navigasyon acik olmali):
  # 1) Tek robot
  roslaunch medinav_gazebo hospital_world.launch robot2:=false humans:=false gui:=false
  roslaunch medinav_navigation navigation.launch robot2:=false rviz:=false panel:=false
  rosrun medinav_navigation benchmark.py --senaryo tek --tekrar 3 --etiket tek_v040

  # 2) Iki robot, filo koordinatoru acik
  roslaunch medinav_gazebo hospital_world.launch gui:=false
  roslaunch medinav_navigation navigation.launch rviz:=false panel:=false
  rosrun medinav_navigation benchmark.py --senaryo filo --tekrar 5 --etiket koordinatorlu

  # 3) Iki robot, koordinator KAPALI (karsilastirma icin)
  roslaunch medinav_navigation navigation.launch rviz:=false panel:=false coordinator:=false
  rosrun medinav_navigation benchmark.py --senaryo filo --tekrar 5 --etiket koordinatorsuz

Cikti: ~/medinav_sonuclar/<etiket>_<tarih>/  (bacaklar.csv, karsilasmalar.csv, yorunge.csv, ozet.txt)
"""
import argparse
import csv
import math
import os
import sys
import threading
import time

import numpy as np
import rospy
import tf2_ros
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import GetModelState, SetModelState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.srv import GetPlan
from std_msgs.msg import Bool
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion, quaternion_from_euler

from medinav_navigation.fleet import RobotAgent, load_locations, wait_for_clock

FRAME, POINTS = load_locations()
FOOTPRINT = (-0.30, 0.20, -0.21, 0.21)   # costmap_common.yaml ile ayni (x_min, x_max, y_min, y_max)
RATE_HZ = 20.0

# robot1'in park / baslangic noktasi (sarj istasyonu yuvasi; eski 'baslangic' noktasi kaldirildi)
EV = "sarj_yuvasi_1"
TEK_ROTA = ["hasta_odasi_3", "radyoloji", "acil_triyaj", "eczane_depo", "bekleme_salonu",
            "hemsire_istasyonu", "hasta_odasi_4", "fizik_tedavi", "hasta_odasi_2", EV]

# ad: {robot: (baslangic_noktasi, hedef_noktasi)}
FILO = {
    "karsi_karsiya": {"robot1": ("kavsak_bati", "kavsak_dogu"),
                      "robot2": ("kavsak_dogu", "kavsak_bati")},
    "kesisen":       {"robot1": ("bati_kanat_kuzey", "dogu_kanat_guney"),
                      "robot2": ("dogu_kanat_kuzey", "bati_kanat_guney")},
    "kapi":          {"robot1": ("hasta_odasi_3", "koridor_merkez"),
                      "robot2": ("koridor_merkez", "hasta_odasi_3")},
}


def ang_diff(a, b):
    d = a - b
    return math.atan2(math.sin(d), math.cos(d))


def heading_to(p, q):
    return math.atan2(q[1] - p[1], q[0] - p[0])


def footprint_pts(step=0.03):
    x0, x1, y0, y1 = FOOTPRINT
    xs = np.arange(x0, x1 + 1e-9, step)
    ys = np.arange(y0, y1 + 1e-9, step)
    edge = [np.c_[xs, np.full(xs.size, y0)], np.c_[xs, np.full(xs.size, y1)],
            np.c_[np.full(ys.size, x0), ys], np.c_[np.full(ys.size, x1), ys]]
    return np.vstack(edge)


FP_EDGE = footprint_pts()


def footprint_gap(pa, pb):
    """Iki dikdortgen ayak izi arasindaki en kucuk mesafe (m); ust uste ise 0."""
    def world(p):
        c, s = math.cos(p[2]), math.sin(p[2])
        return np.c_[p[0] + FP_EDGE[:, 0] * c - FP_EDGE[:, 1] * s,
                     p[1] + FP_EDGE[:, 0] * s + FP_EDGE[:, 1] * c]

    def inside(pts, p):   # pts noktalari p pozundaki ayak izinin icinde mi
        c, s = math.cos(-p[2]), math.sin(-p[2])
        dx, dy = pts[:, 0] - p[0], pts[:, 1] - p[1]
        lx, ly = dx * c - dy * s, dx * s + dy * c
        x0, x1, y0, y1 = FOOTPRINT
        return np.any((lx >= x0) & (lx <= x1) & (ly >= y0) & (ly <= y1))

    A, B = world(pa), world(pb)
    if inside(A, pb) or inside(B, pa):
        return 0.0
    d = A[:, None, :] - B[None, :, :]
    return float(np.sqrt((d ** 2).sum(-1)).min())


class Sampler(object):
    """20 Hz: her robot icin yer gercegi + AMCL tahmini + hiz kaydi."""

    def __init__(self, robots):
        self.robots = robots
        self.get_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        self.tf_buf = tf2_ros.Buffer(rospy.Duration(10.0))
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf)
        self.lock = threading.Lock()
        self.rows = []          # (t, robot, tag, gx, gy, gyaw, v, w, ex, ey, eyaw)
        self.tags = {r: "" for r in robots}
        self.holds = {r: 0 for r in robots}
        self.yields = {r: 0 for r in robots}
        self._hold_state = {r: False for r in robots}
        for r in robots:
            rospy.Subscriber("/%s/fleet/hold" % r, Bool, self._hold_cb, r)
            rospy.Subscriber("/%s/fleet/yield" % r, PoseStamped, self._yield_cb, r)
        self.timer = rospy.Timer(rospy.Duration(1.0 / RATE_HZ), self._tick)

    def _hold_cb(self, msg, r):
        if msg.data and not self._hold_state[r] and self.tags[r]:
            self.holds[r] += 1
        self._hold_state[r] = msg.data

    def _yield_cb(self, msg, r):
        if self.tags[r]:
            self.yields[r] += 1

    def gt(self, r):
        s = self.get_state(r, "")
        p, q = s.pose.position, s.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        tw = s.twist
        v = tw.linear.x * math.cos(yaw) + tw.linear.y * math.sin(yaw)   # ileri hiz
        return p.x, p.y, yaw, v, tw.angular.z

    def est(self, r):
        t = self.tf_buf.lookup_transform(FRAME, "%s/base_footprint" % r, rospy.Time(0))
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                euler_from_quaternion([q.x, q.y, q.z, q.w])[2])

    def _tick(self, _):
        now = rospy.Time.now().to_sec()
        for r in self.robots:
            if not self.tags[r]:
                continue
            try:
                gx, gy, gyaw, v, w = self.gt(r)
                ex, ey, eyaw = self.est(r)
            except (rospy.ServiceException, tf2_ros.TransformException):
                continue
            with self.lock:
                self.rows.append((now, r, self.tags[r], gx, gy, gyaw, v, w, ex, ey, eyaw))

    def start(self, r, tag):
        with self.lock:
            self.tags[r] = tag
            self.holds[r] = self.yields[r] = 0

    def stop(self, r):
        with self.lock:
            self.tags[r] = ""

    def rows_for(self, tag):
        with self.lock:
            return [row for row in self.rows if row[2] == tag]


def smooth(x, n=5):
    if len(x) < n:
        return np.asarray(x, dtype=float)
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def leg_metrics(rows, goal):
    """Bir bacagin orneklerinden metrikler."""
    if len(rows) < 3:
        return {}
    a = np.array([row[3:] for row in rows], dtype=float)   # gx gy gyaw v w ex ey eyaw
    t = np.array([row[0] for row in rows])
    gx, gy, gyaw, v, w, ex, ey, eyaw = a.T
    path = float(np.hypot(np.diff(gx), np.diff(gy)).sum())
    pos_err = np.hypot(ex - gx, ey - gy)
    yaw_err = np.abs([ang_diff(p, q) for p, q in zip(eyaw, gyaw)])
    dt = np.gradient(t)
    dt[dt <= 0] = 1.0 / RATE_HZ
    vs = smooth(v)
    acc = smooth(np.gradient(vs) / dt)
    jerk = np.gradient(acc) / dt
    m = {
        "yol_m": path,
        "kus_ucusu_m": math.hypot(goal[0] - gx[0], goal[1] - gy[0]),
        "son_konum_hatasi_m": math.hypot(goal[0] - gx[-1], goal[1] - gy[-1]),
        "son_yon_hatasi_derece": abs(math.degrees(ang_diff(goal[2], gyaw[-1]))),
        "amcl_ort_hata_m": float(pos_err.mean()),
        "amcl_maks_hata_m": float(pos_err.max()),
        "amcl_rms_hata_m": float(np.sqrt((pos_err ** 2).mean())),
        "amcl_ort_yon_hatasi_derece": float(np.degrees(yaw_err.mean())),
        "maks_hiz_m_s": float(np.abs(vs).max()),
        "ort_hiz_m_s": float(np.abs(v).mean()),
        "maks_ivme_m_s2": float(np.abs(acc).max()),
        "rms_ivme_m_s2": float(np.sqrt((acc ** 2).mean())),
        "rms_jerk_m_s3": float(np.sqrt((jerk ** 2).mean())),
    }
    m["yol_verimliligi"] = m["kus_ucusu_m"] / path if path > 0.01 else float("nan")
    return m


class Bench(object):
    def __init__(self, args):
        self.args = args
        self.robots = rospy.get_param("~robots", None) or self._detect_robots()
        rospy.loginfo("Robotlar: %s", ", ".join(self.robots))
        self.sampler = Sampler(self.robots)
        self.agents = {r: RobotAgent(r, FRAME, retries=2, timeout=args.zaman_asimi,
                                     tf_buffer=self.sampler.tf_buf) for r in self.robots}
        for r, ag in self.agents.items():
            if not ag.wait_for_server(30.0):
                sys.exit("/%s/move_base bulunamadi. navigation.launch acik mi?" % r)
        self.set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.init_pubs = {r: rospy.Publisher("/%s/initialpose" % r, PoseWithCovarianceStamped,
                                             queue_size=1, latch=True) for r in self.robots}
        self.cmd_pubs = {r: rospy.Publisher("/%s/cmd_vel" % r, Twist, queue_size=1)
                         for r in self.robots}
        self.legs, self.encounters = [], []
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.out = os.path.expanduser(os.path.join(args.cikti, "%s_%s" % (args.etiket, stamp)))
        os.makedirs(self.out, exist_ok=True)

    def _detect_robots(self):
        names = rospy.wait_for_message("/gazebo/model_states", ModelStates, 10.0).name
        return [n for n in ("robot1", "robot2") if n in names]

    # ------------------------------------------------------------ yardimcilar
    def teleport(self, poses):
        """poses: {robot: (x, y, yaw)} -> Gazebo'da tasi, AMCL'yi gercek poza ayarla."""
        for r, (x, y, yaw) in poses.items():
            self.cmd_pubs[r].publish(Twist())
            st = ModelState()
            st.model_name = r
            st.reference_frame = "world"
            st.pose.position.x, st.pose.position.y, st.pose.position.z = x, y, 0.0
            q = quaternion_from_euler(0, 0, yaw)
            o = st.pose.orientation
            o.x, o.y, o.z, o.w = q
            self.set_state(st)
        rospy.sleep(1.0)
        for r, (x, y, yaw) in poses.items():
            m = PoseWithCovarianceStamped()
            m.header.frame_id = FRAME
            m.header.stamp = rospy.Time.now()
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            q = quaternion_from_euler(0, 0, yaw)
            o = m.pose.pose.orientation
            o.x, o.y, o.z, o.w = q
            m.pose.covariance[0] = m.pose.covariance[7] = 0.01
            m.pose.covariance[35] = 0.01
            self.init_pubs[r].publish(m)
        rospy.sleep(2.0)
        for r in poses:
            try:
                rospy.ServiceProxy("/%s/move_base/clear_costmaps" % r, Empty)()
            except rospy.ServiceException:
                pass
        rospy.sleep(1.0)

    def plan_ms(self, r, goal):
        """Global planlayicinin (NavFn) mevcut pozdan hedefe yol bulma suresi."""
        try:
            x, y, yaw = self.sampler.est(r)
            srv = rospy.ServiceProxy("/%s/move_base/make_plan" % r, GetPlan)
            s, g = PoseStamped(), PoseStamped()
            s.header.frame_id = g.header.frame_id = FRAME
            s.pose.position.x, s.pose.position.y = x, y
            s.pose.orientation.w = 1.0
            g.pose.position.x, g.pose.position.y = goal[0], goal[1]
            g.pose.orientation.w = 1.0
            t0 = time.time()
            plan = srv(s, g, 0.1).plan.poses
            ms = (time.time() - t0) * 1000.0
            L = sum(math.hypot(b.pose.position.x - a.pose.position.x,
                               b.pose.position.y - a.pose.position.y)
                    for a, b in zip(plan[:-1], plan[1:]))
            return ms, L
        except Exception as e:
            rospy.logwarn("make_plan basarisiz: %s", e)
            return float("nan"), float("nan")

    def run_leg(self, r, name, tag, results):
        goal = POINTS[name]
        ms, plan_len = self.plan_ms(r, goal)
        self.sampler.start(r, tag)
        t0 = rospy.Time.now().to_sec()
        ok = self.agents[r].run([(name,) + tuple(goal)])
        t1 = rospy.Time.now().to_sec()
        holds, yields = self.sampler.holds[r], self.sampler.yields[r]
        self.sampler.stop(r)
        m = leg_metrics(self.sampler.rows_for(tag), goal)
        m.update({"etiket": self.args.etiket, "kayit": tag, "robot": r, "hedef": name,
                  "basari": int(ok), "sure_s": t1 - t0, "plan_ms": ms, "plan_uzunlugu_m": plan_len,
                  "bekleme_sayisi": holds, "cekilme_sayisi": yields})
        results[r] = m
        self.legs.append(m)
        rospy.loginfo("[%s] %s: %s, %.1f s, yol %.2f m, son hata %.3f m, AMCL ort %.3f m",
                      r, name, "BASARILI" if ok else "BASARISIZ", m["sure_s"],
                      m.get("yol_m", float("nan")), m.get("son_konum_hatasi_m", float("nan")),
                      m.get("amcl_ort_hata_m", float("nan")))

    # ------------------------------------------------------------ senaryolar
    def scenario_tek(self):
        r = "robot1"
        for k in range(self.args.tekrar):
            self.teleport({r: POINTS[EV]})
            prev = EV
            for name in TEK_ROTA:
                tag = "tek_t%d_%s-%s" % (k + 1, prev, name)
                self.run_leg(r, name, tag, {})
                prev = name
                if rospy.is_shutdown():
                    return

    def scenario_filo(self):
        if len(self.robots) < 2:
            sys.exit("filo senaryosu icin iki robot gerekli (robot2:=false ile acilmamali).")
        names = self.args.filo or list(FILO)
        for k in range(self.args.tekrar):
            for sc in names:
                spec = FILO[sc]
                starts = {}
                for r, (s, g) in spec.items():
                    sx, sy, _ = POINTS[s]
                    gx, gy, _ = POINTS[g]
                    starts[r] = (sx, sy, heading_to((sx, sy), (gx, gy)))
                # Odanin icinden baslayan robot kapiya donuk baslasin: yatak ucu yonu korunur
                for r, (s, g) in spec.items():
                    if s.startswith("hasta_odasi"):
                        starts[r] = POINTS[s]
                self.teleport(starts)
                results, threads = {}, []
                t0 = rospy.Time.now().to_sec()
                for r, (s, g) in spec.items():
                    tag = "filo_t%d_%s_%s" % (k + 1, sc, r)
                    th = threading.Thread(target=self.run_leg, args=(r, g, tag, results))
                    th.start()
                    threads.append(th)
                for th in threads:
                    th.join()
                makespan = rospy.Time.now().to_sec() - t0
                self.encounters.append(self.encounter_metrics(k + 1, sc, results, makespan))
                if rospy.is_shutdown():
                    return

    def encounter_metrics(self, trial, sc, results, makespan):
        r1, r2 = "robot1", "robot2"
        A = {round(row[0], 2): row for row in self.sampler.rows_for("filo_t%d_%s_%s" % (trial, sc, r1))}
        B = {round(row[0], 2): row for row in self.sampler.rows_for("filo_t%d_%s_%s" % (trial, sc, r2))}
        common = sorted(set(A) & set(B))
        dmin, gmin = float("inf"), float("inf")
        for t in common:
            a, b = A[t], B[t]
            pa, pb = (a[3], a[4], a[5]), (b[3], b[4], b[5])
            d = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
            dmin = min(dmin, d)
            if d < 1.2:
                gmin = min(gmin, footprint_gap(pa, pb))
        if gmin == float("inf"):
            gmin = max(0.0, dmin - 0.65) if dmin < float("inf") else float("nan")
        e = {"etiket": self.args.etiket, "deneme": trial, "senaryo": sc,
             "iki_robot_basarili": int(all(results.get(r, {}).get("basari", 0) for r in (r1, r2))),
             "toplam_sure_s": makespan,
             "robot1_sure_s": results.get(r1, {}).get("sure_s"),
             "robot2_sure_s": results.get(r2, {}).get("sure_s"),
             "min_merkez_mesafesi_m": dmin, "min_ayak_izi_boslugu_m": gmin,
             "temas": int(gmin < 0.02),
             "bekleme_sayisi": sum(results.get(r, {}).get("bekleme_sayisi", 0) for r in (r1, r2)),
             "cekilme_sayisi": sum(results.get(r, {}).get("cekilme_sayisi", 0) for r in (r1, r2))}
        rospy.loginfo("Karsilasma %s (deneme %d): basari=%d, sure %.1f s, min bosluk %.2f m, temas=%d",
                      sc, trial, e["iki_robot_basarili"], makespan, gmin, e["temas"])
        return e

    # ------------------------------------------------------------ cikti
    def save(self):
        def write(fname, rows):
            if not rows:
                return
            keys = []
            for row in rows:
                keys += [k for k in row if k not in keys]
            with open(os.path.join(self.out, fname), "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                for row in rows:
                    w.writerow(row)
        write("bacaklar.csv", self.legs)
        write("karsilasmalar.csv", self.encounters)
        with open(os.path.join(self.out, "yorunge.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "robot", "kayit", "gt_x", "gt_y", "gt_yaw", "v", "w",
                        "amcl_x", "amcl_y", "amcl_yaw"])
            with self.sampler.lock:
                for row in self.sampler.rows:
                    w.writerow(["%.2f" % row[0], row[1], row[2]] + ["%.4f" % x for x in row[3:]])
        lines = ["MediNav deney ozeti - %s" % self.args.etiket, ""]
        if self.legs:
            ok = [l for l in self.legs if l["basari"]]
            lines.append("Bacak: %d/%d basarili (%%%.1f)" % (len(ok), len(self.legs),
                                                            100.0 * len(ok) / len(self.legs)))
            for k in ("sure_s", "yol_m", "son_konum_hatasi_m", "amcl_ort_hata_m",
                      "amcl_maks_hata_m", "maks_ivme_m_s2", "rms_jerk_m_s3", "plan_ms"):
                v = np.array([l.get(k, np.nan) for l in ok], dtype=float)
                if v.size:
                    lines.append("  %-22s ort %.3f  std %.3f  min %.3f  maks %.3f" % (
                        k, np.nanmean(v), np.nanstd(v), np.nanmin(v), np.nanmax(v)))
        if self.encounters:
            lines.append("")
            for sc in sorted({e["senaryo"] for e in self.encounters}):
                es = [e for e in self.encounters if e["senaryo"] == sc]
                lines.append("%s: %d/%d basarili, temas %d, ort sure %.1f s, ort min bosluk %.2f m" % (
                    sc, sum(e["iki_robot_basarili"] for e in es), len(es),
                    sum(e["temas"] for e in es), np.mean([e["toplam_sure_s"] for e in es]),
                    np.nanmean([e["min_ayak_izi_boslugu_m"] for e in es])))
        with open(os.path.join(self.out, "ozet.txt"), "w") as f:
            f.write("\n".join(lines) + "\n")
        print("\n".join(lines))
        print("\nSonuclar: %s" % self.out)


def main():
    p = argparse.ArgumentParser(description="MediNav deney betigi")
    p.add_argument("--senaryo", choices=["tek", "filo", "hepsi"], default="tek")
    p.add_argument("--tekrar", type=int, default=3)
    p.add_argument("--etiket", default="deney", help="sonuc klasoru/etiket (or. koordinatorlu)")
    p.add_argument("--filo", nargs="*", choices=list(FILO), help="yalnizca bu filo senaryolari")
    p.add_argument("--zaman-asimi", dest="zaman_asimi", type=float, default=240.0,
                   help="bir hedef icin en uzun sure (s)")
    p.add_argument("--cikti", default="~/medinav_sonuclar")
    args = p.parse_args(rospy.myargv(argv=sys.argv)[1:])

    rospy.init_node("medinav_benchmark")
    wait_for_clock()
    b = Bench(args)
    try:
        if args.senaryo in ("tek", "hepsi"):
            b.scenario_tek()
        if args.senaryo in ("filo", "hepsi"):
            b.scenario_filo()
    finally:
        b.save()


if __name__ == "__main__":
    main()
