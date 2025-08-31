# -*- coding: UTF-8 -*-
import time
import requests
import argparse


def once_test(ip):
    try:
        print("GET access_token")
        res = requests.get(
            "http://{}:8020/api/v1/token?appid=admin&secret=Admin123".format(ip)).json()
        if res["code"] == 0:
            print("BEFORE DESTROY")
            rs = requests.get(
                "http://{}:8020/api/v1/destroy?access_token={}".format(ip, res["access_token"])).json()
            if rs["code"] == 0:
                print("DONE. SUCCESS")
            else:
                print("DONE. ERROR")
    except:
        pass
    finally:
        pass
    pass


if __name__ == "__main__":
    parse = argparse.ArgumentParser(
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parse.add_argument("-n", "--number", type=int, default=400,
                       help="the number of times the test was performed")
    parse.add_argument("-d", "--duration",  type=float, default=5.0,
                       help="Test Execution Interval seconds")
    parse.add_argument("-r", "--remote", type=str, default="192.168.1.20",
                       help="remote address")
    args = parse.parse_args()
    print('Args:', args)
    for i in range(args.number):
        print("TEST COUNT: {}".format(i+1))
        once_test(args.remote)
        time.sleep(args.duration)
    pass
