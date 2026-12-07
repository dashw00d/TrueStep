# Third-Party Notices

TrueStep incorporates ports and translations of the following permissive open-source software:

## FreeBSD msun / Sun Microsystems fdlibm

`src/TrueStep.Math/DetMath.cs` is a direct C# transliteration of FreeBSD's `msun` (`lib/msun/src`), derived from Sun Microsystems' `fdlibm` (with FreeBSD's subsequent fixes and V8's `exp(1.0) == e` preference).

```
====================================================
Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.

Developed at SunPro, a Sun Microsystems, Inc. business.
Permission to use, copy, modify, and distribute this
software is freely granted, provided that this notice
is preserved.
====================================================

(e_exp.c and e_pow.c)
====================================================
Copyright (C) 2004 by Sun Microsystems, Inc. All rights reserved.

Permission to use, copy, modify, and distribute this
software is freely granted, provided that this notice
is preserved.
====================================================
```
