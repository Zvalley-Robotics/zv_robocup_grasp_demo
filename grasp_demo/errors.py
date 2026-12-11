class GraspRetry(Exception):
    """当前抓取未完成。"""


class GraspAbort(Exception):
    """退出信号或 ROS 上下文关闭，终止当前抓取。"""
