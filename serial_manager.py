import fcntl
import os
import time
import atexit
import threading


class SerialPortManager:
    """
    串口管理器：飞镖优先，视觉持续
    飞镖发送时立即中断视觉，发送完成后恢复视觉
    """

    def __init__(self, lock_file="/tmp/serial_port.lock"):
        self.lock_file = lock_file
        self.dart_active = False  # 飞镖发送状态
        self.visual_paused = False  # 视觉暂停状态
        self.lock = threading.RLock()
        self._dart_fd = None
        self._visual_fd = None
        self._create_lock_file()
        atexit.register(self.cleanup)

    def _create_lock_file(self):
        """创建锁文件"""
        if not os.path.exists(self.lock_file):
            with open(self.lock_file, 'w') as f:
                f.write("Serial Port Lock File")

    def acquire_for_dart(self, timeout=3):
        """
        飞镖系统获取串口（最高优先级）
        立即中断视觉系统，获取串口控制权
        """
        with self.lock:
            self.dart_active = True
            self.visual_paused = True

        start_time = time.time()
        try:
            fd = open(self.lock_file, 'r+')
        except Exception as e:
            print(f"打开锁文件失败: {e}")
            self._release_dart_control()
            return False

        while time.time() - start_time < timeout:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with self.lock:
                    self._dart_fd = fd
                return True
            except (IOError, BlockingIOError):
                time.sleep(0.01)

        try:
            fd.close()
        except Exception:
            pass
        self._release_dart_control()
        return False

    def acquire_for_visual(self, timeout=0.1):
        """
        视觉系统获取串口（低优先级）
        只有在飞镖系统不活跃时才能获取
        """
        with self.lock:
            if self.dart_active:
                return False  # 飞镖活跃时视觉不能获取

        start_time = time.time()
        try:
            fd = open(self.lock_file, 'r+')
        except Exception as e:
            print(f"视觉系统打开锁文件失败: {e}")
            return False

        while time.time() - start_time < timeout:
            try:
                with self.lock:
                    if self.dart_active:
                        fd.close()
                        return False

                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with self.lock:
                    self._visual_fd = fd
                return True
            except (IOError, BlockingIOError):
                time.sleep(0.001)

        fd.close()
        return False

    def _release_dart_control(self):
        """释放飞镖控制权"""
        with self.lock:
            self.dart_active = False
            self.visual_paused = False

    def release_dart(self):
        """飞镖系统释放串口"""
        with self.lock:
            fd = self._dart_fd
            self._dart_fd = None

        if fd:
            try:
                fcntl.flock(fd, fcntl.LOCK_UN)
                fd.close()
            except Exception as e:
                print(f"飞镖释放锁失败: {e}")

        self._release_dart_control()

    def release_visual(self):
        """视觉系统释放串口"""
        with self.lock:
            fd = self._visual_fd
            self._visual_fd = None

        if fd:
            try:
                fcntl.flock(fd, fcntl.LOCK_UN)
                fd.close()
            except Exception as e:
                print(f"视觉释放锁失败: {e}")

    def is_visual_allowed(self):
        """检查视觉系统是否允许发送"""
        with self.lock:
            return not self.dart_active and not self.visual_paused

    def cleanup(self):
        """清理资源"""
        self.release_dart()
        self.release_visual()


# 全局串口管理器实例
serial_manager = SerialPortManager()
