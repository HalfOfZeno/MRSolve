'==============================================================================
' MR005 - builds the whole MR005 skeleton from MR005_variables.txt (rev F, 4 Nov 2026, SimSuite MR005 export).
' Rev F = rev E (MR004_build_car_E.bas) for MR005, FORMULA STUDENT 2027 RULES ONLY: the head-restraint pad defaults to
'   40 mm (FS T 5.7.2; was 38, FSAE T.2.8.7.b), the packaging sketch is MR005_Packaging, the default file is
'   reports\MR005\MR005_variables.txt, and the tube sizes / classes come from the FS T 3.2.1 Table 2 member optimiser
'   (the harness-bar struts are class B under FS: restraint-harness attachment). Topology and OPT_* switches = rev E.
' Rev E = rev D (MR002_build_car_D.bas) + the MR003 front-bay add-on + the MR004 frame-member optimiser:
'   * TUBES BY SIZE, NOT BY CLASS. With N_SKU in the file every tube is drawn into the sketch of its optimised size,
'     MR002_Tubes_S1 .. MR002_Tubes_S<N_SKU> (S1 = lightest). SKU<n>_OD / SKU<n>_WALL give the section of each one,
'     SKU_<MEMBER> = n the size of each member (0 = the optimiser removed it - not drawn). A member with no SKU_ entry
'     falls back to SKU_CLASS_<A|B|C|NS> and is reported in the final message. A file without N_SKU draws the rev D
'     class sketches MR002_Tubes_A / _B / _C exactly as before.
'   * MOUNT BRACES. BRACE<k>_AX..BZ (k = 1..N_BRACE, left side; mirrored, a left-right lateral drawn once) with
'     BRACE<k>_SKU: the short braces the optimiser added so the pickups load nodes, not mid-tube.
'   * OPT_FRONT_ROCKER_UP: front rocker lateral on the UPPER bulkhead support (MR003 v3 / MR004).
'   * OPT_FLFAI_POST (default 1): a post under the front lower front-leg pickup when no other post is within 30 mm.
'   * OPT_POST_TO_UPPER: the front-bay pickup posts run from the lower to the UPPER bulkhead support (crossing the diagonal).
'   * OPT_PEDAL_TRAY: floor laterals at the FLFAI / FUFAI post feet - the pedal box sits on them (pass 2).
'   * OPT_REAR_DAMPER_BRIDGE + RDB_X: a lateral between the engine-mount runs C / D at ENG_LAT_R_Z - the rear damper eyes
'     hang under it (MR004 rear actuation on tubes).
'   * Toe-link post: when RTLI_X is ahead of the Main Hoop upper-SIS node the post top lands on the Upper SIS (rev D left
'     it floating short of the rear diagonal).
'   * MR004_Packaging: the pedal-box envelope (PEDAL_*) and every ENV_<NAME> keep-out box.
'   * MR002_Diff_Mount also draws the OPT_DIFF_NODES load path: the carrier structure must deliver the chain pull into the
'     rear-post NODES at the base lateral and the rear engine lateral (reference lines - the carrier plates are team CAD).
' Sketches: MR002_Hardpoints, _ControlArms, _Rocker_Damper, _Tubes_S1.._S<n> (or _A/_B/_C), _Tabs, _Engine_Mounts,
' _Diff_Mount, _Harness_HR, _Driver_Ref, MR005_Packaging. Then run MR005_weldment_F.bas in an empty part.
' Frame: origin front axle centre on the ground, mm, X rearward, Z up, +Y side drawn, -Y mirrored (OPT_MIRROR = 1).
' RE-RUN: an existing sketch is renamed "_OLD<hhmm>", never deleted.
' UNTESTED: written without access to SolidWorks. Run on a COPY first.
'==============================================================================
Option Explicit

Const MM As Double = 0.001
Const PI As Double = 3.14159265358979
Const DEFAULT_FILE As String = "C:\Users\yoges\Documents\FSAE_SimSuite\reports\MR005\MR005_variables.txt"

Dim swApp As SldWorks.SldWorks
Dim swModel As SldWorks.ModelDoc2
Dim sm As SldWorks.SketchManager
Dim V As Object
Dim curName As String
Dim nOK As Long, nFail As Long, nMissing As Long, nArcFallback As Long
Dim MIRROR As Boolean
Dim logTxt As String, skuLog As String
Dim curCls As String, tcls As String
Dim nSku As Long

'------------------------------------------------------------------ helpers ---
Function G(n As String) As Double
    If V.Exists(n) Then
        G = V(n)
    Else
        nMissing = nMissing + 1: logTxt = logTxt & "MISSING " & n & vbCrLf: G = 0
    End If
End Function

Function GetOpt(n As String, ByVal dflt As Double) As Double
    If V.Exists(n) Then GetOpt = V(n) Else GetOpt = dflt
End Function

Function H(base As String) As Variant
    H = Array(G(base & "_X"), G(base & "_Y"), G(base & "_Z"))
End Function

Function P3(ByVal x As Double, ByVal y As Double, ByVal z As Double) As Variant
    P3 = Array(x, y, z)
End Function

Function Mir(p As Variant) As Variant
    Mir = Array(p(0), -p(1), p(2))
End Function

Function Lerp(a As Variant, b As Variant, ByVal t As Double) As Variant
    Lerp = Array(a(0) + (b(0) - a(0)) * t, a(1) + (b(1) - a(1)) * t, a(2) + (b(2) - a(2)) * t)
End Function

Function YAtX(ByVal x As Double, ByVal x0 As Double, ByVal y0 As Double, ByVal x1 As Double, ByVal y1 As Double) As Double
    YAtX = y0 + (y1 - y0) * (x - x0) / (x1 - x0)
End Function

Function Max2(ByVal a As Double, ByVal b As Double) As Double
    If a > b Then Max2 = a Else Max2 = b
End Function

' sketch code of a tube: "S<n>" from SKU_<key> (MR004 member optimiser), else the rev D size class
Function SK(key As String, dflt As String) As String
    If nSku <= 0 Then SK = dflt: Exit Function
    If V.Exists("SKU_" & key) Then
        SK = "S" & CStr(CLng(V("SKU_" & key)))
    ElseIf V.Exists("SKU_CLASS_" & dflt) Then
        SK = "S" & CStr(CLng(V("SKU_CLASS_" & dflt)))
        If InStr(skuLog, key & " ") = 0 Then skuLog = skuLog & key & " "
    Else
        SK = "S1"
        If InStr(skuLog, key & " ") = 0 Then skuLog = skuLog & key & " "
    End If
End Function

Function LoadVars(path As String) As Boolean
    Dim ff As Integer, all As String, rows As Variant, i As Long, txt As String, p2 As Long, pe As Long
    Set V = CreateObject("Scripting.Dictionary")
    If Dir(path) = "" Then Exit Function
    ff = FreeFile
    Open path For Binary Access Read As #ff
    all = Space$(LOF(ff))
    Get #ff, , all
    Close #ff
    all = Replace(Replace(all, vbCrLf, vbLf), vbCr, vbLf)
    rows = Split(all, vbLf)
    For i = LBound(rows) To UBound(rows)
        txt = Trim$(rows(i))
        If Left$(txt, 1) = Chr$(34) Then
            p2 = InStr(2, txt, Chr$(34))
            pe = InStr(p2 + 1, txt, "=")
            If p2 > 1 And pe > 0 Then V(Mid$(txt, 2, p2 - 2)) = Val(Mid$(txt, pe + 1))
        End If
    Next i
    LoadVars = (V.Count > 0)
End Function

'------------------------------------------------------------ sketch plumbing -
Sub BeginSketch(nm As String)
    Dim f As Object
    Set f = swModel.FeatureByName(nm)
    If Not f Is Nothing Then f.Name = nm & "_OLD" & Format(Now, "hhmm")
    swModel.ClearSelection2 True
    sm.Insert3DSketch True
    sm.AddToDB = True
    curName = nm
End Sub

Sub EndSketch()
    Dim f As Object
    sm.AddToDB = False
    sm.Insert3DSketch True
    Set f = swModel.FeatureByPositionReverse(0)
    If Not f Is Nothing Then f.Name = curName
End Sub

'--------------------------------------------------------------- primitives ---
Sub Pnt(p As Variant)
    Dim s As Object
    Set s = sm.CreatePoint(p(0) * MM, p(1) * MM, p(2) * MM)
    If s Is Nothing Then nFail = nFail + 1 Else nOK = nOK + 1
End Sub

Sub PntS(p As Variant)
    Pnt p
    If MIRROR Then Pnt Mir(p)
End Sub

Sub Ln(a As Variant, b As Variant)
    Dim s As Object
    If curCls <> "" And tcls <> curCls Then Exit Sub
    If Abs(a(0) - b(0)) + Abs(a(1) - b(1)) + Abs(a(2) - b(2)) < 0.01 Then Exit Sub
    Set s = sm.CreateLine(a(0) * MM, a(1) * MM, a(2) * MM, b(0) * MM, b(1) * MM, b(2) * MM)
    If s Is Nothing Then nFail = nFail + 1 Else nOK = nOK + 1
End Sub

Sub LnS(a As Variant, b As Variant)
    Ln a, b
    If MIRROR Then Ln Mir(a), Mir(b)
End Sub

Sub LatY(ByVal x As Double, ByVal y As Double, ByVal z As Double)
    Ln P3(x, y, z), P3(x, -y, z)
End Sub

Sub Arc(p1 As Variant, pm As Variant, p2 As Variant, c As Variant, ByVal r As Double)
    Dim s As Object, k As Long
    If curCls <> "" And tcls <> curCls Then Exit Sub
    On Error Resume Next
    Set s = sm.Create3PointArc(p1(0) * MM, p1(1) * MM, p1(2) * MM, p2(0) * MM, p2(1) * MM, p2(2) * MM, pm(0) * MM, pm(1) * MM, pm(2) * MM)
    On Error GoTo 0
    If Not s Is Nothing Then
        nOK = nOK + 1
    Else
        nArcFallback = nArcFallback + 1
        Dim prev As Variant, cur As Variant, t As Double, nSeg As Long
        Dim v1 As Variant, v2 As Variant, ang As Double, sa As Double, cs As Double, l1 As Double, l2 As Double
        v1 = Array(p1(0) - c(0), p1(1) - c(1), p1(2) - c(2))
        v2 = Array(p2(0) - c(0), p2(1) - c(1), p2(2) - c(2))
        l1 = Sqr(v1(0) * v1(0) + v1(1) * v1(1) + v1(2) * v1(2))
        l2 = Sqr(v2(0) * v2(0) + v2(1) * v2(1) + v2(2) * v2(2))
        If l1 < 0.000001 Or l2 < 0.000001 Then
            Ln p1, p2
            Exit Sub
        End If
        cs = (v1(0) * v2(0) + v1(1) * v2(1) + v1(2) * v2(2)) / (l1 * l2)
        If cs > 1 Then cs = 1
        If cs < -1 Then cs = -1
        ang = ArcCos(cs): sa = Sin(ang)
        nSeg = 12
        prev = p1
        For k = 1 To nSeg
            t = k / nSeg
            If sa < 0.000001 Then
                cur = Lerp(p1, p2, t)
            Else
                cur = Array(c(0) + (Sin((1 - t) * ang) * v1(0) + Sin(t * ang) * v2(0)) / sa, _
                            c(1) + (Sin((1 - t) * ang) * v1(1) + Sin(t * ang) * v2(1)) / sa, _
                            c(2) + (Sin((1 - t) * ang) * v1(2) + Sin(t * ang) * v2(2)) / sa)
            End If
            Ln prev, cur
            prev = cur
        Next k
    End If
End Sub

Function ArcCos(ByVal x As Double) As Double
    If x >= 1 Then ArcCos = 0: Exit Function
    If x <= -1 Then ArcCos = PI: Exit Function
    ArcCos = Atn(-x / Sqr(-x * x + 1)) + 2 * Atn(1)
End Function

'================================================================ SKETCH 1 ====
Sub Sketch_Hardpoints()
    Dim b As Variant
    BeginSketch "MR002_Hardpoints"
    For Each b In Array("FLBJO", "FLFAI", "FLRAI", "FUBJO", "FUFAI", "FURAI", "TRO", "TRI", "FWC", _
                        "RLBJO", "RLFAI", "RLRAI", "RUBJO", "RUFAI", "RURAI", "RTLO", "RTLI", "RWC")
        PntS H(CStr(b))
    Next b
    EndSketch
End Sub

'================================================================ SKETCH 2 ====
Sub Sketch_ControlArms()
    BeginSketch "MR002_ControlArms"
    LnS H("FLBJO"), H("FLFAI"): LnS H("FLBJO"), H("FLRAI")
    LnS H("FUBJO"), H("FUFAI"): LnS H("FUBJO"), H("FURAI")
    LnS H("FLBJO"), H("FUBJO")
    LnS H("TRO"), H("TRI")
    LnS H("FWC"), H("FLBJO"): LnS H("FWC"), H("FUBJO")
    LnS H("RLBJO"), H("RLFAI"): LnS H("RLBJO"), H("RLRAI")
    LnS H("RUBJO"), H("RUFAI"): LnS H("RUBJO"), H("RURAI")
    LnS H("RLBJO"), H("RUBJO")
    LnS H("RTLO"), H("RTLI")
    LnS H("RWC"), H("RLBJO"): LnS H("RWC"), H("RUBJO")
    EndSketch
End Sub

'================================================================ SKETCH 2b ===
Sub Sketch_Rocker_Damper()
    Dim b As Variant
    BeginSketch "MR002_Rocker_Damper"
    For Each b In Array("FPRO", "FBCP", "FBCPR", "FBCDA", "FDCP", "FRP1", "FRP2", "RPRO", "RBCP", "RBCPR", "RBCDA", "RDCP", "RRP1", "RRP2")
        PntS H(CStr(b))
    Next b
    LnS H("FLBJO"), H("FPRO")
    LnS H("FPRO"), H("FBCPR")
    LnS H("FBCP"), H("FBCPR"): LnS H("FBCP"), H("FBCDA")
    LnS H("FBCDA"), H("FDCP")
    LnS H("FRP1"), H("FRP2")
    LnS H("RLBJO"), H("RPRO")
    LnS H("RPRO"), H("RBCPR")
    LnS H("RBCP"), H("RBCPR"): LnS H("RBCP"), H("RBCDA")
    LnS H("RBCDA"), H("RDCP")
    LnS H("RRP1"), H("RRP2")
    EndSketch
End Sub

'============================================================ FRAME SKETCHES ==
Sub Sketch_Frame()
    Dim c As Variant, codes As Variant, k As Long
    If nSku > 0 Then
        ReDim codes(0 To nSku - 1)
        For k = 1 To nSku: codes(k - 1) = "S" & CStr(k): Next k
    Else
        codes = Array("A", "B", "C")
    End If
    For Each c In codes
        curCls = CStr(c): tcls = ""
        BeginSketch "MR002_Tubes_" & curCls
        Draw_Hoops_Bulkhead
        Draw_Tubes
        Draw_Braces
        EndSketch
    Next c
    curCls = "": tcls = ""
    Check_USIS
End Sub

Function MHXf(ByVal z As Double) As Double
    MHXf = G("MH_X") + (z - G("MH_BASE_Z")) * Tan(GetOpt("MH_LEAN", 0) * PI / 180)
End Function

Function MHYf(ByVal z As Double) As Double
    If z <= G("MH_ZTAPER") Then
        MHYf = G("MH_Y")
    Else
        MHYf = G("MH_Y") - (G("MH_Y") - G("MH_YBEND")) * (z - G("MH_ZTAPER")) / (G("MH_ZBEND") - G("MH_ZTAPER"))
    End If
End Function

Function MHP(ByVal y As Double, ByVal ws As Double) As Variant
    Dim ln0 As Double
    ln0 = GetOpt("MH_LEAN", 0) * PI / 180
    MHP = P3(G("MH_X") + ws * Sin(ln0), y, G("MH_BASE_Z") + ws * Cos(ln0))
End Function

'================================================================ SKETCH 3 ====
Sub Draw_Hoops_Bulkhead()
    Dim bx As Double, bhy As Double, z0 As Double, z1 As Double
    bx = G("BH_X"): bhy = G("BH_Y"): z0 = G("BH_Z0"): z1 = G("BH_Z1")
    '--- front bulkhead (F.3.2.1.a) -----------------------------------------------
    tcls = SK("BULKHEAD_SIDE", "B")
    Ln P3(bx, bhy, z0), P3(bx, bhy, z1): Ln P3(bx, -bhy, z0), P3(bx, -bhy, z1)
    tcls = SK("BULKHEAD_TOP", "B"): Ln P3(bx, bhy, z1), P3(bx, -bhy, z1)
    tcls = SK("BULKHEAD_BOTTOM", "B"): Ln P3(bx, bhy, z0), P3(bx, -bhy, z0)
    '--- Front Hoop (Size A) ---------------------------------------------------------
    tcls = SK("FRONT_HOOP", "A")
    Dim fx As Double, fy As Double, fz0 As Double, ft As Double, fr As Double, yc As Double, zc As Double
    fx = G("FH_X"): fy = G("FH_Y"): fz0 = G("FH_BASE_Z"): ft = G("FH_ZTOP"): fr = G("FH_R")
    yc = fy - fr: zc = ft - fr
    Dim s As Double
    For s = 1 To -1 Step -2
        If s = 1 Or MIRROR Then
            Ln P3(fx, s * fy, fz0), P3(fx, s * fy, zc)
            Arc P3(fx, s * fy, zc), P3(fx, s * (yc + fr * Cos(PI / 4)), zc + fr * Sin(PI / 4)), P3(fx, s * yc, ft), P3(fx, s * yc, zc), fr
        End If
    Next s
    Ln P3(fx, yc, ft), P3(fx, -yc, ft)
    '--- Main Hoop (Size A), leaned MH_LEAN deg ----------------------------------------
    tcls = SK("MAIN_HOOP", "A")
    Dim mhy As Double, mz0 As Double, mzt As Double, myb As Double, mzb As Double, mr As Double
    Dim lean As Double, cl As Double, wst As Double, wsb As Double
    mhy = G("MH_Y"): mz0 = G("MH_BASE_Z"): mzt = G("MH_ZTAPER"): myb = G("MH_YBEND"): mzb = G("MH_ZBEND"): mr = G("MH_R")
    lean = GetOpt("MH_LEAN", 0) * PI / 180: cl = Cos(lean)
    wst = (mzt - mz0) / cl: wsb = (mzb - mz0) / cl
    Dim ul As Double, uy As Double, uz As Double, cth As Double, th As Double, sth As Double, ny As Double, nz As Double, nl As Double
    ul = Sqr((mhy - myb) ^ 2 + (wsb - wst) ^ 2)
    If ul < 0.001 Then ul = 1
    uy = -(mhy - myb) / ul: uz = (wsb - wst) / ul
    cth = -uy
    th = ArcCos(cth): sth = Sin(th)
    ny = -1 - cth * uy: nz = 0 - cth * uz
    nl = Sqr(ny * ny + nz * nz): ny = ny / nl: nz = nz / nl
    Dim p1y As Double, p1w As Double, p2y As Double, p2w As Double, pmy As Double, pmw As Double, ccy As Double, ccw As Double, ph As Double
    p1y = myb: p1w = wsb
    ccy = myb + mr * ny: ccw = wsb + mr * nz
    p2y = myb + mr * (sth * uy + (1 - cth) * ny): p2w = wsb + mr * (sth * uz + (1 - cth) * nz)
    ph = th / 2
    pmy = ccy + mr * (Sin(ph) * uy - Cos(ph) * ny): pmw = ccw + mr * (Sin(ph) * uz - Cos(ph) * nz)
    For s = 1 To -1 Step -2
        If s = 1 Or MIRROR Then
            Ln MHP(s * mhy, 0), MHP(s * mhy, wst)
            Ln MHP(s * mhy, wst), MHP(s * myb, wsb)
            Arc MHP(s * p1y, p1w), MHP(s * pmy, pmw), MHP(s * p2y, p2w), MHP(s * ccy, ccw), mr
        End If
    Next s
    Ln MHP(p2y, p2w), MHP(-p2y, p2w)
End Sub

'================================================================ SKETCH 4 ====
Sub Draw_Tubes()
    Dim bx As Double, bhy As Double, z0 As Double, z1 As Double
    Dim fx As Double, fy As Double, fz0 As Double, mhy As Double
    Dim px As Double, py As Double, pzt As Double, sisz As Double
    Dim uf As Double, ur As Double, f7 As Double
    bx = G("BH_X"): bhy = G("BH_Y"): z0 = G("BH_Z0"): z1 = G("BH_Z1")
    fx = G("FH_X"): fy = G("FH_Y"): fz0 = G("FH_BASE_Z"): mhy = G("MH_Y")
    px = G("POST_X"): py = G("POST_Y"): pzt = G("POST_ZTOP"): sisz = G("SIS_LO_Z")
    If V.Exists("USIS_F_Z") Then uf = G("USIS_F_Z") Else uf = Max2(G("FURAI_Z"), G("USIS_MIN_Z"))
    ur = G("RUFAI_Z")
    f7 = G("FLRAI_Z")
    Dim BT As Variant, BB As Variant, F1 As Variant, F7p As Variant, F8 As Variant
    Dim M1 As Variant, M8 As Variant, PB As Variant, PT As Variant
    BT = P3(bx, bhy, z1): BB = P3(bx, bhy, z0)
    F1 = P3(fx, fy, fz0): F7p = P3(fx, fy, f7): F8 = P3(fx, fy, uf)
    M1 = P3(MHXf(sisz), mhy, sisz): M8 = P3(MHXf(ur), mhy, ur)
    PB = P3(px, py, sisz): PT = P3(px, py, pzt)
    Dim FUp As Variant, upz As Double, dmode As Long
    upz = GetOpt("FUP_Z", uf)
    FUp = P3(fx, fy, upz)
    dmode = CLng(GetOpt("OPT_DIAG_TOP", 0))

    '--- front bay (F.3.2.1.b) ---------------------------------------------------------
    tcls = SK("FBHS_LOWER", "C"): LnS BB, F1
    tcls = SK("FBHS_UPPER", "C"): LnS BT, FUp
    If dmode <> 0 Then
        tcls = SK("FBHS_DIAGONAL", "C"): LnS BT, F1
        Dim vk As Variant, tbp As Double, pLo As Variant, pHi As Variant, keys As Variant, xs As Variant, k As Long
        Dim xfl As Double, nPost As Long
        xfl = G("FLFAI_X")
        If GetOpt("OPT_FLFAI_POST", 1) <> 0 And Abs(xfl - G("FUFAI_X")) > 30 And Abs(xfl - G("RACK_LAT_X")) > 30 Then
            keys = Array("FUFAI_POST", "RACK_POST", "FLFAI_POST"): xs = Array(G("FUFAI_X"), G("RACK_LAT_X"), xfl)
        Else
            keys = Array("FUFAI_POST", "RACK_POST"): xs = Array(G("FUFAI_X"), G("RACK_LAT_X"))
        End If
        For k = LBound(xs) To UBound(xs)
            tbp = (xs(k) - bx) / (fx - bx)
            pLo = Lerp(BB, F1, tbp)
            If GetOpt("OPT_POST_TO_UPPER", 0) <> 0 Then pHi = Lerp(BT, FUp, tbp) Else pHi = Lerp(BT, F1, tbp)   ' MR004: posts to the upper support
            tcls = SK(CStr(keys(k)), "C"): LnS pLo, pHi
            If GetOpt("OPT_PEDAL_TRAY", 0) <> 0 And (CStr(keys(k)) = "FUFAI_POST" Or CStr(keys(k)) = "FLFAI_POST") Then
                tcls = SK("PEDAL_TRAY_LATERAL_" & Left$(CStr(keys(k)), 5), "C")      ' MR004 pass 2: pedal tray lateral at the post foot
                LatY xs(k), pLo(1), pLo(2)
            End If
        Next k
    Else
        tcls = SK("FBHS_DIAGONAL", "C"): LnS BB, F8
    End If
    Dim fr As Double, fhbz As Double, fhby As Double
    fr = G("FH_R"): fhbz = G("FHB_Z")
    fhby = (fy - fr) + Sqr(fr * fr - (fhbz - (G("FH_ZTOP") - fr)) ^ 2)
    tcls = SK("FH_BRACE", "B"): LnS BT, P3(fx, fhby, fhbz)
    Dim sx As Double, t As Double, SP As Variant
    sx = G("STRUT_X"): t = (sx - fx) / (M8(0) - fx)
    SP = Lerp(F8, M8, t)
    tcls = SK("FH_STRUT", "C")
    If GetOpt("OPT_STRUT", 1) <> 0 Then LnS P3(fx, fhby, fhbz), SP

    '--- side impact structure (F.3.2.1.e) ------------------------------------------------
    tcls = SK("SIS_LOWER", "B"): LnS F1, M1
    tcls = SK("SIS_UPPER", "B"): LnS F8, M8
    tcls = SK("SIS_DIAGONAL", "B"): LnS F1, M8

    '--- Front Hoop laterals ------------------------------------------------------------
    tcls = SK("FH_BASE_LATERAL", "C"): LatY fx, fy, fz0
    tcls = SK("FH_LOWER_PICKUP_LATERAL", "C"): LatY fx, fy, f7
    tcls = SK("FH_USIS_LATERAL", "C"): If GetOpt("OPT_FH_UF", 1) <> 0 Then LatY fx, fy, uf
    tcls = SK("FH_UPPER_PICKUP_LATERAL", "C"): If GetOpt("OPT_FURAI_LAT", 0) <> 0 Then LatY fx, fy, G("FURAI_Z")
    tcls = SK("FH_A_FRAME", "C"): Ln F7p, P3(fx, 0, fz0): Ln Mir(F7p), P3(fx, 0, fz0)

    '--- floor --------------------------------------------------------------------------
    Dim x1 As Double, x2 As Double
    x1 = G("FLOOR_X1"): x2 = G("FLOOR_X2")
    tcls = SK("FLOOR_LATERAL_1", "C"): LatY x1, YAtX(x1, fx, fy, M1(0), mhy), sisz
    tcls = SK("FLOOR_LATERAL_2", "B"): LatY x2, YAtX(x2, fx, fy, M1(0), mhy), sisz
    tcls = SK("FLOOR_X_BRACE", "C")
    Ln P3(fx, fy, sisz), P3(x2, -YAtX(x2, fx, fy, M1(0), mhy), sisz)
    Ln P3(fx, -fy, sisz), P3(x2, YAtX(x2, fx, fy, M1(0), mhy), sisz)

    '--- rack lateral ---------------------------------------------------------------------
    Dim rx As Double, tr As Double, RK As Variant
    rx = G("RACK_LAT_X"): tr = (rx - bx) / (fx - bx)
    tcls = SK("RACK_LATERAL", "C")
    If dmode <> 0 Then
        RK = Lerp(BB, F1, tr)
        LatY rx, RK(1), G("RACK_LAT_Z")
    Else
        RK = Lerp(BB, F8, tr)
        LatY rx, RK(1), RK(2)
    End If

    '--- front rocker / damper laterals --------------------------------------------------
    If G("OPT_FRONT_ROCKER_LAT") <> 0 Then
        Dim dx As Double, rkx As Double, A1 As Variant, A2 As Variant
        dx = G("FDCP_X"): rkx = G("FBCP_X")
        A1 = Lerp(BT, FUp, (dx - bx) / (fx - bx))
        If GetOpt("OPT_FRONT_ROCKER_UP", 0) <> 0 Then
            A2 = Lerp(BT, FUp, (rkx - bx) / (fx - bx))       ' rocker lateral on the UPPER support (MR003 v3 / MR004)
        Else
            A2 = Lerp(BB, F1, (rkx - bx) / (fx - bx))        ' rev D: lower support
        End If
        tcls = SK("DAMPER_LATERAL", "C"): LatY dx, A1(1), A1(2)
        tcls = SK("ROCKER_LATERAL", "C"): LatY rkx, A2(1), A2(2)
    End If

    '--- Main Hoop laterals, harness bar, head-restraint bars ------------------------------
    Dim mzt As Double, bz As Double, zh As Variant
    mzt = G("MH_ZTAPER"): bz = G("MH_BRACE_Z")
    tcls = SK("MH_BASE_LATERAL", "B"): LatY MHXf(sisz), mhy, sisz
    tcls = SK("MH_LOWER_PICKUP_LATERAL", "C"): LatY MHXf(G("RLFAI_Z")), mhy, G("RLFAI_Z")
    tcls = SK("FRONT_ENGINE_LATERAL", "C"): LatY MHXf(G("ENG_LAT_F_Z")), mhy, G("ENG_LAT_F_Z")
    If GetOpt("OPT_HR", 0) <> 0 Then
        For Each zh In Array(G("HR_Z1"), G("HR_Z2"))
            tcls = SK("HR_BAR_Z" & Format(CDbl(zh), "0"), "C")
            LatY MHXf(CDbl(zh)), MHYf(CDbl(zh)), CDbl(zh)
        Next zh
    End If
    tcls = SK("SHOULDER_HARNESS_BAR", "A"): LatY MHXf(mzt), mhy, mzt
    tcls = SK("MH_BRACE", "B"): LnS P3(MHXf(bz), MHYf(bz), bz), PT

    '--- rear box ---------------------------------------------------------------------------
    tcls = SK("REAR_POST", "C"): LnS PB, PT
    tcls = SK("REAR_LOWER_RAIL", "C"): LnS M1, PB
    tcls = SK("REAR_UPPER_RAIL", "C"): LnS PT, M8
    tcls = SK("REAR_DIAGONAL", "C"): LnS M8, PB
    tcls = SK("HARNESS_BAR_STRUT", "C"): LnS P3(MHXf(mzt), mhy, mzt), PT
    Dim lx As Double, tx As Double, tzd As Double, ty As Double, TT As Variant
    lx = G("LPSTRUT_X")
    tcls = SK("REAR_LOWER_PICKUP_STRUT", "C")
    If GetOpt("OPT_LPSTRUT", 1) <> 0 Then LnS P3(MHXf(G("RLFAI_Z")), mhy, G("RLFAI_Z")), P3(lx, YAtX(lx, M1(0), mhy, px, py), sisz)
    tx = G("RTLI_X")
    If dmode <> 0 Then
        tcls = SK("TOE_LINK_POST", "C")
        ty = YAtX(tx, M1(0), mhy, px, py)
        If tx < M8(0) Then
            ' rev E: the post top lands on the Upper SIS (F8 -> M8) when the toe link is ahead of the Main Hoop node
            TT = Lerp(F8, M8, (tx - F8(0)) / (M8(0) - F8(0)))
            LnS P3(tx, ty, sisz), TT
            logTxt = logTxt & "toe-link post top on the Upper SIS (RTLI_X ahead of the MH node)" & vbCrLf
        Else
            tzd = M8(2) + (PB(2) - M8(2)) * ((tx - M8(0)) / (px - M8(0)))
            LnS P3(tx, ty, sisz), P3(tx, YAtX(tx, M8(0), mhy, px, py), tzd)
        End If
    Else
        tcls = SK("TOE_LINK_STRUT", "C"): LnS H("RTLI"), P3(tx, YAtX(tx, M1(0), mhy, px, py), sisz)
    End If
    tcls = SK("REAR_BASE_LATERAL", "C"): LatY px, py, sisz
    tcls = SK("REAR_ENGINE_LATERAL", "C"): LatY px, py, G("ENG_LAT_R_Z")
    tcls = SK("REAR_TOP_LATERAL", "C"): LatY px, py, pzt

    '--- engine mount runs ------------------------------------------------------------------
    tcls = SK("ENGINE_MOUNT_A", "C"): Ln H_ENG("ENG_A"), P3(MHXf(G("ENG_LAT_F_Z")), mhy, G("ENG_LAT_F_Z"))
    tcls = SK("ENGINE_MOUNT_B", "C"): Ln H_ENG("ENG_B"), P3(MHXf(G("ENG_LAT_F_Z")), -mhy, G("ENG_LAT_F_Z"))
    tcls = SK("ENGINE_MOUNT_C", "C"): Ln H_ENG("ENG_C"), P3(px, G("ENG_C_TY"), G("ENG_LAT_R_Z"))
    tcls = SK("ENGINE_MOUNT_D", "C"): Ln H_ENG("ENG_D"), P3(px, G("ENG_D_TY"), G("ENG_LAT_R_Z"))

    '--- rear damper bridge (MR004) ---------------------------------------------------------
    If GetOpt("OPT_REAR_DAMPER_BRIDGE", 0) <> 0 Then
        Dim xb As Double, EC As Variant, ED As Variant, ECt As Variant, EDt As Variant
        xb = G("RDB_X")
        EC = H_ENG("ENG_C"): ED = H_ENG("ENG_D")
        ECt = P3(px, G("ENG_C_TY"), G("ENG_LAT_R_Z")): EDt = P3(px, G("ENG_D_TY"), G("ENG_LAT_R_Z"))
        tcls = SK("REAR_DAMPER_BRIDGE", "C")
        Ln Lerp(EC, ECt, (xb - EC(0)) / (ECt(0) - EC(0))), Lerp(ED, EDt, (xb - ED(0)) / (EDt(0) - ED(0)))
    End If
End Sub

'-------- MR004 mount braces (optimiser): left side + mirror; a left-right lateral is drawn once ----------------------
Sub Draw_Braces()
    Dim k As Long, n As Long, a As Variant, b As Variant
    n = CLng(GetOpt("N_BRACE", 0))
    For k = 1 To n
        a = P3(G("BRACE" & k & "_AX"), G("BRACE" & k & "_AY"), G("BRACE" & k & "_AZ"))
        b = P3(G("BRACE" & k & "_BX"), G("BRACE" & k & "_BY"), G("BRACE" & k & "_BZ"))
        tcls = "S" & CStr(CLng(GetOpt("BRACE" & k & "_SKU", 1)))
        If nSku <= 0 Then tcls = "C"
        If Abs(a(1) + b(1)) < 1 Or (Abs(a(1)) < 1 And Abs(b(1)) < 1) Then
            Ln a, b                                   ' lateral (or on the centreline): once
        Else
            LnS a, b
        End If
    Next k
End Sub

Sub Check_USIS()
    Dim lo As Double, hi As Double, od As Double, uf As Double, ur As Double, sisz As Double
    sisz = G("SIS_LO_Z"): ur = G("RUFAI_Z")
    If V.Exists("USIS_F_Z") Then uf = G("USIS_F_Z") Else uf = Max2(G("FURAI_Z"), G("USIS_MIN_Z"))
    od = G("TUBE_OD"): lo = sisz - od / 2 + 290: hi = sisz - od / 2 + 345
    If uf + od / 2 < lo Or uf + od / 2 > hi Or ur + od / 2 < lo Or ur + od / 2 > hi Then
        logTxt = logTxt & "WARNING: USIS top edge outside " & Format(lo, "0.0") & ".." & Format(hi, "0.0") & " (front " & Format(uf + od / 2, "0.0") & ", rear " & Format(ur + od / 2, "0.0") & ")" & vbCrLf
    End If
    If GetOpt("MH_LEAN", 0) >= 10 Then logTxt = logTxt & "WARNING: MH_LEAN >= 10 deg (F.5.8.3)" & vbCrLf
End Sub

'================================================================ SKETCH 4b ===
Sub Sketch_Tabs()
    Dim b As Variant, f As Variant
    BeginSketch "MR002_Tabs"
    For Each b In Array("FLFAI", "FUFAI", "FLRAI", "FURAI", "RLFAI", "RUFAI", "RLRAI", "RURAI", "RTLI", "FBCP", "FDCP", "TRI", "RBCP", "RDCP")
        If V.Exists(CStr(b) & "_TFX") Then
            f = Array(G(CStr(b) & "_TFX"), G(CStr(b) & "_TFY"), G(CStr(b) & "_TFZ"))
            LnS f, H(CStr(b))
        ElseIf CStr(b) <> "RBCP" And CStr(b) <> "RDCP" Then
            nMissing = nMissing + 1: logTxt = logTxt & "MISSING tab foot " & CStr(b) & vbCrLf
        End If
    Next b
    EndSketch
End Sub

Function H_ENG(base As String) As Variant
    H_ENG = Array(G(base & "_X"), G(base & "_Y"), G(base & "_Z"))
End Function

Sub Circ_XZ(ByVal cx As Double, ByVal cz As Double, ByVal r As Double, ByVal n As Long)
    Dim k As Long, a0 As Double, a1 As Double
    For k = 0 To n - 1
        a0 = 2 * PI * k / n: a1 = 2 * PI * (k + 1) / n
        Ln P3(cx + r * Cos(a0), 0, cz + r * Sin(a0)), P3(cx + r * Cos(a1), 0, cz + r * Sin(a1))
    Next k
End Sub

'================================================================ SKETCH 5 ====
Sub Sketch_Engine_Mounts()
    Dim A As Variant, B As Variant, C As Variant, D As Variant
    A = H_ENG("ENG_A"): B = H_ENG("ENG_B"): C = H_ENG("ENG_C"): D = H_ENG("ENG_D")
    BeginSketch "MR002_Engine_Mounts"
    Pnt A: Pnt B: Pnt C: Pnt D
    Ln A, B: Ln B, C: Ln C, D: Ln D, A
    Pnt P3(G("SPR_X"), G("SPR_Y"), G("SPR_Z"))
    Ln P3(G("SPR_X"), -250, G("SPR_Z")), P3(G("SPR_X"), 250, G("SPR_Z"))
    If G("OPT_ENGINE_BOX") <> 0 Then
        WireBox G("ENGBOX_X0"), G("ENGBOX_X1"), -G("ENGBOX_Y"), G("ENGBOX_Y"), G("ENGBOX_Z0"), G("ENGBOX_Z1")
    End If
    EndSketch
End Sub

'================================================================ SKETCH 5b ===
Sub Sketch_Diff_Mount()
    Dim spr As Variant, dc As Variant, dsp As Variant, dr As Variant, dl As Variant, s As Double
    spr = P3(G("SPR_X"), G("SPR_Y"), G("SPR_Z"))
    dc = P3(G("DIFF_X"), G("DIFF_Y"), G("DIFF_Z"))
    dsp = P3(G("DIFF_X"), G("DIFF_Y") + G("FLANGE_DY"), G("DIFF_Z"))
    dr = P3(G("DIFF_X"), G("DIFF_Y") + G("DIFF_HALF"), G("DIFF_Z"))
    dl = P3(G("DIFF_X"), G("DIFF_Y") - G("DIFF_HALF"), G("DIFF_Z"))
    BeginSketch "MR002_Diff_Mount"
    Pnt spr: Pnt dc: Pnt dsp: Pnt dr: Pnt dl
    Ln spr, dsp
    Ln dl, dr
    Ln dr, H("RWC")
    Ln dl, Mir(H("RWC"))
    If GetOpt("OPT_DIFF_NODES", 0) <> 0 Then
        ' MR004: the carrier structure must deliver the chain pull into the rear-post NODES (reference lines only)
        For s = 1 To -1 Step -2
            Ln dc, P3(G("POST_X"), s * G("POST_Y"), G("SIS_LO_Z"))
            Ln dc, P3(G("POST_X"), s * G("POST_Y"), G("ENG_LAT_R_Z"))
        Next s
    End If
    EndSketch
End Sub

'================================================================ SKETCH 6 ====
Sub Sketch_Harness_HR()
    Dim zt As Double, L As Double, sn As Double, cs As Double, s0 As Double, s1 As Double, w As Double, t0 As Double, t1 As Double
    Dim k As Long
    zt = G("MH_ZTAPER")
    BeginSketch "MR002_Harness_HR"
    LatY MHXf(zt), MHYf(zt), zt
    Ln P3(GetOpt("DRV_SH_X", 1101.6), 0, GetOpt("DRV_SH_Z", 648.5)), P3(MHXf(zt), 0, zt)
    If GetOpt("OPT_HR", 0) <> 0 Then
        LatY MHXf(G("HR_Z1")), MHYf(G("HR_Z1")), G("HR_Z1")
        LatY MHXf(G("HR_Z2")), MHYf(G("HR_Z2")), G("HR_Z2")
    End If
    L = GetOpt("MH_LEAN", 0) * PI / 180: sn = Sin(L): cs = Cos(L)
    s0 = GetOpt("PAD_S0", 685): s1 = GetOpt("PAD_S1", 975): w = GetOpt("PAD_W", 180) / 2
    t0 = G("TUBE_OD") / 2: t1 = t0 + GetOpt("PAD_T", 40)   ' FS T 5.7.2: pad >= 40 mm
    Dim ia As Long, ib As Long, ic As Long, ss As Double, oo As Double, yy As Double
    Dim cor(0 To 7) As Variant
    For ia = 0 To 1
        For ib = 0 To 1
            For ic = 0 To 1
                If ia = 0 Then ss = s0 Else ss = s1
                If ib = 0 Then oo = t0 Else oo = t1
                If ic = 0 Then yy = -w Else yy = w
                cor(ia + 2 * ib + 4 * ic) = P3(G("MH_X") + ss * sn - oo * cs, yy, G("MH_BASE_Z") + ss * cs + oo * sn)
            Next ic
        Next ib
    Next ia
    For k = 0 To 7
        If (k And 1) = 0 Then Ln cor(k), cor(k + 1)
        If (k And 2) = 0 Then Ln cor(k), cor(k + 2)
        If (k And 4) = 0 Then Ln cor(k), cor(k + 4)
    Next k
    EndSketch
End Sub

'================================================================ SKETCH 7 ====
Sub Sketch_Driver()
    Dim hip As Variant, sh As Variant, hd As Variant, kn As Variant, ft As Variant, toe As Variant, wt As Variant, wb As Variant
    hip = P3(GetOpt("DRV_HIP_X", 864), 0, GetOpt("DRV_HIP_Z", 220))
    sh = P3(GetOpt("DRV_SH_X", 1101.6), 0, GetOpt("DRV_SH_Z", 648.5))
    hd = P3(GetOpt("DRV_HEAD_X", 1150.2), 0, GetOpt("DRV_HEAD_Z", 924.3))
    kn = P3(GetOpt("DRV_KNEE_X", 437.4), 0, GetOpt("DRV_KNEE_Z", 392))
    ft = P3(GetOpt("DRV_FOOT_X", 52.8), 0, GetOpt("DRV_FOOT_Z", 139.5))
    toe = P3(GetOpt("DRV_TOE_X", -56.9), 0, GetOpt("DRV_TOE_Z", 306.7))
    wt = P3(GetOpt("SW_TOP_X", 444.3), 0, GetOpt("SW_TOP_Z", 698.1))
    wb = P3(GetOpt("SW_BOT_X", 487.7), 0, GetOpt("SW_BOT_Z", 451.9))
    BeginSketch "MR002_Driver_Ref"
    Pnt hip: Pnt sh: Pnt hd: Pnt kn: Pnt ft: Pnt toe
    Ln hip, sh: Ln sh, hd: Ln hip, kn: Ln kn, ft: Ln ft, toe
    Ln wt, wb
    Circ_XZ hd(0), hd(2), GetOpt("DRV_HEADR", 150), 48
    Circ_XZ hd(0), hd(2), GetOpt("DRV_HEADR", 150) + 55, 48
    Circ_XZ kn(0), kn(2), 75, 24
    EndSketch
End Sub

'================================================================ SKETCH 8 ====
' MR004_Packaging: pedal-box envelope (PEDAL_*) + every ENV_<NAME> keep-out box (nothing structural may enter them)
Sub WireBox(ByVal x0 As Double, ByVal x1 As Double, ByVal y0 As Double, ByVal y1 As Double, ByVal z0 As Double, ByVal z1 As Double)
    Ln P3(x0, y0, z0), P3(x1, y0, z0): Ln P3(x0, y1, z0), P3(x1, y1, z0)
    Ln P3(x0, y0, z1), P3(x1, y0, z1): Ln P3(x0, y1, z1), P3(x1, y1, z1)
    Ln P3(x0, y0, z0), P3(x0, y1, z0): Ln P3(x1, y0, z0), P3(x1, y1, z0)
    Ln P3(x0, y0, z1), P3(x0, y1, z1): Ln P3(x1, y0, z1), P3(x1, y1, z1)
    Ln P3(x0, y0, z0), P3(x0, y0, z1): Ln P3(x0, y1, z0), P3(x0, y1, z1)
    Ln P3(x1, y0, z0), P3(x1, y0, z1): Ln P3(x1, y1, z0), P3(x1, y1, z1)
End Sub

Sub Sketch_Packaging()
    Dim k As Variant, nm As String, n As Long
    BeginSketch "MR005_Packaging"
    If V.Exists("PEDAL_X0") Then
        WireBox G("PEDAL_X0"), G("PEDAL_X1"), -G("PEDAL_Y"), G("PEDAL_Y"), G("PEDAL_Z0"), G("PEDAL_Z1")
        n = n + 1
    End If
    For Each k In V.Keys
        nm = CStr(k)
        If Left$(nm, 4) = "ENV_" And Right$(nm, 3) = "_X0" Then
            nm = Left$(nm, Len(nm) - 3)
            WireBox G(nm & "_X0"), G(nm & "_X1"), G(nm & "_Y0"), G(nm & "_Y1"), G(nm & "_Z0"), G(nm & "_Z1")
            n = n + 1
        End If
    Next k
    EndSketch
    logTxt = logTxt & "MR005_Packaging: " & n & " envelope boxes" & vbCrLf
End Sub

'================================================================== main ======
Sub main()
    Set swApp = Application.SldWorks
    Set swModel = swApp.ActiveDoc
    If swModel Is Nothing Then MsgBox "Open the frame part first.": Exit Sub
    If swModel.GetType <> 1 Then MsgBox "Active document is not a part.": Exit Sub
    Set sm = swModel.SketchManager
    If Not sm.ActiveSketch Is Nothing Then MsgBox "Close the open sketch first.": Exit Sub

    Dim path As String
    path = InputBox("Path to MR005_variables.txt", "MR005 build (rev F)", DEFAULT_FILE)
    If path = "" Then Exit Sub
    If Not LoadVars(path) Then MsgBox "Could not read " & path: Exit Sub
    Dim req As Variant, q As Variant, miss As String
    req = Array("BH_X", "BH_Y", "BH_Z0", "BH_Z1", "DIFF_HALF", "DIFF_X", "DIFF_Y", "DIFF_Z", "ENGBOX_X0", "ENGBOX_X1", "ENGBOX_Y", "ENGBOX_Z0", _
                "ENGBOX_Z1", "ENG_A_X", "ENG_A_Y", "ENG_A_Z", "ENG_B_X", "ENG_B_Y", "ENG_B_Z", "ENG_C_TY", "ENG_C_X", "ENG_C_Y", "ENG_C_Z", "ENG_D_TY", _
                "ENG_D_X", "ENG_D_Y", "ENG_D_Z", "ENG_LAT_F_Z", "ENG_LAT_R_Z", "FBCDA_X", "FBCPR_X", "FBCP_X", "FDCP_X", "FHB_Z", "FH_BASE_Z", "FH_R", _
                "FH_X", "FH_Y", "FH_ZTOP", "FLANGE_DY", "FLBJO_X", "FLFAI_X", "FLOOR_X1", "FLOOR_X2", "FLRAI_Z", "FUFAI_X", "FURAI_Z", "LPSTRUT_X", _
                "MH_BASE_Z", "MH_BRACE_Z", "MH_R", "MH_X", "MH_Y", "MH_YBEND", "MH_ZBEND", "MH_ZTAPER", "OPT_ENGINE_BOX", "OPT_FRONT_ROCKER_LAT", _
                "OPT_MIRROR", "POST_X", "POST_Y", "POST_ZTOP", "RACK_LAT_X", "RBCP_X", "RDCP_X", "RLFAI_Z", "RTLI_X", "RUFAI_Z", "RWC_X", "SIS_LO_Z", _
                "SPR_X", "SPR_Y", "SPR_Z", "STRUT_X", "TRI_X", "TRO_X", "TUBE_OD", "USIS_MIN_Z")
    For Each q In req
        If Not V.Exists(CStr(q)) Then miss = miss & q & "  "
    Next q
    If Len(miss) > 0 Then
        MsgBox "The variable file is missing these names (stale or wrong file?):" & vbCrLf & miss & vbCrLf & vbCrLf & "Nothing was drawn.", vbCritical
        Exit Sub
    End If
    MIRROR = (G("OPT_MIRROR") <> 0)
    nSku = CLng(GetOpt("N_SKU", 0))

    On Error Resume Next
    Dim eq As Object
    Set eq = swModel.GetEquationMgr
    eq.FilePath = path
    eq.LinkToFile = True
    eq.UpdateValuesFromExternalEquationFile
    On Error GoTo 0

    nOK = 0: nFail = 0: nMissing = 0: nArcFallback = 0: logTxt = "": skuLog = ""
    Sketch_Hardpoints
    Sketch_ControlArms
    Sketch_Rocker_Damper
    Sketch_Frame
    If GetOpt("OPT_TABS", 0) <> 0 Then Sketch_Tabs
    Sketch_Engine_Mounts
    Sketch_Diff_Mount
    Sketch_Harness_HR
    Sketch_Driver
    Sketch_Packaging
    swModel.ViewZoomtofit2
    Dim sizes As String, k As Long
    If nSku > 0 Then
        For k = 1 To nSku
            sizes = sizes & "  S" & k & " = " & Format(GetOpt("SKU" & k & "_OD", 0), "0.00") & " x " & Format(GetOpt("SKU" & k & "_WALL", 0), "0.00") & vbCrLf
        Next k
        If skuLog <> "" Then logTxt = logTxt & "members without SKU_ (class default used): " & skuLog & vbCrLf
    End If
    MsgBox "MR005 built (rev F): frame sketches " & IIf(nSku > 0, "MR002_Tubes_S1..S" & nSku & " by tube size:" & vbCrLf & sizes, "MR002_Tubes_A/B/C by class") & _
           "braces: " & CLng(GetOpt("N_BRACE", 0)) & vbCrLf & "Entities: " & nOK & "   failed: " & nFail & "   missing variables: " & nMissing & _
           "   arcs as polylines: " & nArcFallback & vbCrLf & logTxt
End Sub
