import os
import rosbag
import pandas as pd
import numpy as np
from datetime import datetime, timedelta


def flatten_message(msg, prefix=''):
    """
    递归展开消息，将所有属性展开为单独的列
    """
    result = {}
    for attr in msg.__slots__:
        value = getattr(msg, attr)
        full_name = f"{prefix}{attr}" if prefix else attr

        # 处理基本类型
        if isinstance(value, (int, float, str, bool)):
            result[full_name] = value

            # 处理数组
        elif isinstance(value, list):
            result[full_name] = str(value)

            # 处理嵌套消息
        elif hasattr(value, '__slots__'):
            nested = flatten_message(value, prefix=f"{full_name}.")
            result.update(nested)

            # 处理其他类型
        else:
            result[full_name] = str(value)

    return result


def export_bag_to_csv(bag_path):
    # 创建与 bag 文件同名的输出目录
    output_dir = os.path.splitext(bag_path)[0] + '_csv'
    os.makedirs(output_dir, exist_ok=True)

    # 打开 bag 文件
    bag = rosbag.Bag(bag_path)

    # 获取 bag 文件的开始时间
    start_time = bag.get_start_time()
    beijing_time = datetime.fromtimestamp(start_time) + timedelta(hours=8)
    time_prefix = beijing_time.strftime('%Y%m%d_%H%M%S')

    # 获取所有话题
    topics = bag.get_topics()

    # 遍历话题并导出
    for topic in topics:
        # 创建用于存储消息的列表
        messages = []

        # 读取特定话题的所有消息
        for _, msg, t in bag.read_messages(topics=[topic]):
            # 展开消息并添加时间戳
            flat_msg = flatten_message(msg)
            flat_msg['timestamp'] = t.to_sec()
            messages.append(flat_msg)

            # 如果有消息
        if messages:
            # 创建 DataFrame
            df = pd.DataFrame(messages)

            # 生成文件名（使用北京时间+话题名）
            safe_topic_name = topic.replace('/', '_').strip('_')
            filename = f"{time_prefix}_{safe_topic_name}.csv"
            file_path = os.path.join(output_dir, filename)

            # 导出 CSV
            df.to_csv(file_path, index=False)
            print(f"导出 {file_path}")

            # 关闭 bag 文件
    bag.close()
    print(f"完成处理 {bag_path}")


def process_all_bags(directory):
    # 遍历目录中的所有 .bag 文件
    for filename in os.listdir(directory):
        if filename.endswith('.bag'):
            bag_path = os.path.join(directory, filename)
            export_bag_to_csv(bag_path)

        # 使用示例


if __name__ == '__main__':
    # 指定包含 bag 文件的目录
    bag_directory = '.'  # 当前目录
    process_all_bags(bag_directory)

    # python rosbag2csv
    # python rosbag2csv.py  /path/to/bag/directory