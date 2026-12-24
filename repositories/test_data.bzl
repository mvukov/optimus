""" Handles import of external repositories with test data.
"""

load("@bazel_tools//tools/build_defs/repo:http.bzl", "http_file")

def test_data():
    http_file(
        name = "test_data_csail",
        urls = ["https://www.ipb.uni-bonn.de/html/projects/radish/csail.corrected.png"],
        sha256 = "86345085e6e902d8bf9466504c648c66b8982c2e171fed99fc220210d71f54f7",
        downloaded_file_path = "scsail_corrected.png",
    )
