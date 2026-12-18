youbot_description
==================

Robot description in form of URDF files and meshes

## Formatting

XML/xacro files are formatted with [xmlformatter](https://github.com/pamoller/xmlformatter), CMake with [gersemi](https://github.com/BlankSpruce/gersemi):

```bash
xmlformat --indent 2 --blanks --selfclose --preserve-attributes --eof-newline \
    --overwrite package.xml $(git ls-files '*.xacro' '*.urdf')
gersemi -i CMakeLists.txt
```

See the [MuJoCo arm model](mujoco/README.md) for the fixed-base scene and viewer command.
