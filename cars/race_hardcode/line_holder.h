// The line sensors without their destructor. The library's destructor frees the arrays that its own
// calibrate() allocates; hardcode.ino calibrates itself, and keeping the destructor would still link
// malloc/free (about 600 bytes of flash). A .h file, so the Arduino prototype generator skips it.
#pragma once
union LineHolder
{
  Pololu3piPlus32U4::LineSensors s;
  LineHolder() : s() {}
  ~LineHolder() {}
};
