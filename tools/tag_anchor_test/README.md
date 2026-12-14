Desktop test for the tag yaw anchor (renders a synthetic AprilTag, injects yaw drift into the head
filter, checks the anchor removes it). Build from the repo root:

    CPP=code/mobile/android/PhoneVR/app/src/main/cpp; AT=$CPP/third_party/apriltag
    mkdir -p /tmp/at && for f in $AT/*.c $AT/common/*.c; do gcc -O2 -w -c -I$AT -I$AT/common $f -o /tmp/at/$(basename $f .c).o; done
    g++ -std=c++17 -O2 -Itools/tag_anchor_test/stub -I$CPP -I$AT -I$AT/common tools/tag_anchor_test/test_anchor.cpp /tmp/at/*.o -lpthread -lm -o /tmp/test_anchor && /tmp/test_anchor

Prints "ALL OK" when all 8 combinations of sensor orientation (0/90/180/270) and phone direction pass.
