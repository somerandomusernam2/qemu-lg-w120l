package app.w120l.emu

import android.app.*
import android.content.Intent
import android.graphics.*
import android.graphics.drawable.*
import android.content.res.ColorStateList
import android.os.*
import android.provider.OpenableColumns
import android.view.*
import android.widget.*
import org.json.*
import java.io.*
import java.nio.*
import java.nio.channels.FileChannel
import java.security.MessageDigest
import java.util.concurrent.Executors
import java.util.zip.GZIPInputStream
import kotlin.concurrent.thread

class MainActivity : Activity() {
    private val ink by lazy{getColor(R.color.ink)}
    private val surface by lazy{getColor(R.color.surface)}
    private val tonal by lazy{getColor(R.color.tonal)}
    private val accent by lazy{getColor(R.color.accent)}
    private val pale by lazy{getColor(R.color.pale)}
    private val primaryText by lazy{getColor(R.color.primary_text)}
    private val onAccent by lazy{getColor(R.color.on_accent)}
    private val medium=Typeface.create("sans-serif-medium",Typeface.NORMAL)
    private val modes=listOf("save","stock","modified")
    private val names=listOf("Saved watch","Stock setup","Modified")
    private var mode="save"
    private val base get()=filesDir
    private var resetRequest="none"
    private val queue=Executors.newSingleThreadExecutor()
    @Volatile private var pipe:BufferedWriter?=null
    @Volatile private var closing=false
    @Volatile private var running=false
    private var pending=""
    private var last=JSONObject()
    private var visible=true
    private var page=0
    private lateinit var pages:FrameLayout
    private lateinit var status:TextView
    private lateinit var summary:TextView
    private lateinit var pairing:TextView
    private lateinit var progress:TextView
    private lateinit var details:TextView
    private lateinit var caller:TextView
    private lateinit var screen:ImageView
    private lateinit var modeButton:Button
    private val tabs=mutableListOf<LinearLayout>()
    private val metrics=mutableListOf<TextView>()
    private val fields=linkedMapOf<String,EditText>()
    private var pixels:MappedByteBuffer?=null
    private val bitmap=Bitmap.createBitmap(320,320,Bitmap.Config.ARGB_8888)
    private var seq=-1
    private fun dp(x:Int)=(x*resources.displayMetrics.density+.5f).toInt()
    private fun shape(c:Int,r:Int=14)=GradientDrawable().apply{setColor(c);cornerRadius=dp(r).toFloat()}
    private fun column()=LinearLayout(this).apply{orientation=LinearLayout.VERTICAL}
    private fun LinearLayout.row()=LinearLayout(this@MainActivity).also{addView(it,-1,-2)}
    private fun LinearLayout.label(s:String,size:Int=14,color:Int=pale)=TextView(this@MainActivity).also{
        it.text=s; it.textSize=size.toFloat();it.setTextColor(color)
        it.setPadding(dp(6),dp(7),dp(6),dp(7));addView(it,-1,-2)
    }
    private fun LinearLayout.title(s:String)=label(s,21,primaryText).apply{typeface=medium}
    private fun ripple(color:Int,r:Int)=RippleDrawable(
        ColorStateList.valueOf(getColor(R.color.ripple)),shape(color,r),shape(Color.WHITE,r))
    private fun LinearLayout.card():LinearLayout {
        val group=column().apply {
            background=shape(surface,24)
            setPadding(dp(10),dp(10),dp(10),dp(12))
        }
        addView(group,LinearLayout.LayoutParams(-1,-2).apply{bottomMargin=dp(14)})
        return group
    }
    private enum class Tone { Tonal, Primary, Destructive }
    private fun LinearLayout.action(s:String,tone:Tone=Tone.Tonal,click:()->Unit):Button{
        val b=Button(this@MainActivity).apply{
            text=s;isAllCaps=false;textSize=14f;minWidth=0;minimumWidth=0
            minHeight=dp(48);minimumHeight=dp(48);typeface=medium
            stateListAnimator=null
            setTextColor(when(tone){
                Tone.Primary->onAccent
                Tone.Destructive->getColor(R.color.on_error)
                else->primaryText
            })
            background=ripple(when(tone){
                Tone.Primary->accent
                Tone.Destructive->getColor(R.color.error)
                else->tonal
            },28)
            setPadding(dp(4),dp(8),dp(4),dp(8))
            setOnClickListener{click()}
        }
        val m=if(orientation==LinearLayout.HORIZONTAL) LinearLayout.LayoutParams(0,-2,1f)
            else LinearLayout.LayoutParams(-1,-2)
        m.setMargins(dp(3),dp(4),dp(3),dp(4));addView(b,m)
        return b
    }
    private fun LinearLayout.entry(name:String,v:String=""):EditText{
        val caption=label(name,13,pale)
        return EditText(this@MainActivity).also{
            it.id=View.generateViewId();caption.labelFor=it.id
            it.setSingleLine();it.setText(v);it.setTextColor(primaryText);it.textSize=16f
            it.setPadding(dp(14),dp(12),dp(14),dp(12))
            it.minimumHeight=dp(52)
            it.background=StateListDrawable().apply{
                addState(intArrayOf(android.R.attr.state_focused),shape(ink,12).apply{setStroke(dp(2),accent)})
                addState(intArrayOf(),shape(ink,12).apply{setStroke(dp(1),getColor(R.color.outline))})
            }
            addView(it,LinearLayout.LayoutParams(-1,-2).apply{setMargins(dp(4),0,dp(4),dp(8))})
        }
    }
    private fun panel():LinearLayout{
        val scroll=ScrollView(this)
        val c=column();c.setPadding(dp(14),dp(8),dp(14),dp(16))
        scroll.addView(c,-1,-2);pages.addView(scroll,-1,-1)
        return c
    }
    private fun navigation(nav:LinearLayout){
        nav.setBackgroundColor(surface)
        val icons=listOf(R.drawable.nav_watch,R.drawable.nav_sensors,R.drawable.nav_radio,R.drawable.nav_pair)
        listOf("Watch","Sensors","Radio","Pair").forEachIndexed{i,name->
            val tab=column().apply{
                gravity=Gravity.CENTER
                setPadding(0,dp(10),0,dp(10))
                background=ripple(Color.TRANSPARENT,18)
                contentDescription=name
                setOnClickListener{show(i)}
            }
            tab.addView(ImageView(this).apply{
                setImageResource(icons[i]);setPadding(0,dp(4),0,dp(4))
            },dp(62),dp(32))
            tab.label(name,12).apply{
                gravity=Gravity.CENTER;typeface=medium;setPadding(0,dp(4),0,0)
                importantForAccessibility=View.IMPORTANT_FOR_ACCESSIBILITY_NO
            }
            nav.addView(tab,LinearLayout.LayoutParams(0,-2,1f))
            tabs+=tab
        }
    }
    private fun show(i:Int){
        page=i
        tabs.forEachIndexed{n,tab->
            val active=i==n
            pages.getChildAt(n).visibility=if(active) View.VISIBLE else View.GONE
            tab.isSelected=active
            (tab.getChildAt(0) as ImageView).apply{
                background=if(active)shape(getColor(R.color.indicator),20) else null
                setColorFilter(if(active)getColor(R.color.on_indicator) else pale)
            }
            (tab.getChildAt(1) as TextView).setTextColor(if(active)accent else pale)
        }
    }
    override fun onCreate(saved:Bundle?){
        super.onCreate(saved)
        mode="save"
        pending=saved?.getString("pending")?:""
        val root=column();root.setBackgroundColor(ink)
        root.setOnApplyWindowInsetsListener{v,w->
            val insets=w.getInsets(WindowInsets.Type.systemBars() or WindowInsets.Type.displayCutout() or WindowInsets.Type.ime())
            v.setPadding(insets.left,insets.top,insets.right,insets.bottom);w
        }
        window.setDecorFitsSystemWindows(false)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        root.row().apply{
            gravity=Gravity.CENTER_VERTICAL
            setPadding(dp(20),dp(6),dp(13),0)
            val name=TextView(this@MainActivity)
            name.text="LG W120L";name.setTextColor(primaryText);name.textSize=23f;name.typeface=medium
            addView(name,LinearLayout.LayoutParams(0,-2,1f))
            modeButton=action(names[modes.indexOf(mode)]){selectMode()}.apply{
                setTextColor(accent)
                setCompoundDrawablesRelativeWithIntrinsicBounds(null,null,getDrawable(R.drawable.expand),null)
                setPadding(dp(10),dp(6),dp(4),dp(6))
            }
        }
        status=root.label("Preparing watch…",14,accent).apply{
            setPadding(dp(20),dp(2),dp(20),dp(8))
        }
        pages=FrameLayout(this);root.addView(pages,LinearLayout.LayoutParams(-1,0,1f))
        navigation(root.row())
        watchPanel()
        settings(panel(),"Sensors",listOf("battery","accel","gyro","mag","orient","heart_rate","steps","ppg_raw","ppg_touch","on_wrist","pressure","light","prox","temp","humidity","gps"))
        radioPanel()
        companionPanel()
        setContentView(root)
        show(0)
        screen.post(refresh)
        start()
    }
    private fun watchPanel(){
        val pageRoot=panel()
        val c=pageRoot.card()
        val frame=FrameLayout(this).apply{
            setPadding(0,dp(8),0,dp(14))
        }
        c.addView(frame,-1,-2)
        screen=ImageView(this).apply{
            background=shape(Color.BLACK,2000);clipToOutline=true
            elevation=dp(6).toFloat()
            scaleType=ImageView.ScaleType.FIT_XY;setImageBitmap(bitmap)
            contentDescription="Watch touch screen"
        }
        frame.addView(screen,FrameLayout.LayoutParams(1,1,Gravity.CENTER))
        frame.addOnLayoutChangeListener{_,l,_,r,_,_,_,_,_->
            val size=minOf(r-l-dp(10),dp(420))
            if(size>0 && screen.layoutParams.width!=size)
                screen.layoutParams=FrameLayout.LayoutParams(size,size,Gravity.CENTER)
        }
        screen.setOnTouchListener{v,e->
            v.parent.requestDisallowInterceptTouchEvent(true)
            val down=e.actionMasked!=MotionEvent.ACTION_UP && e.actionMasked!=MotionEvent.ACTION_CANCEL
            fun axis(key:String,pos:Float,size:Int)=event("abs",JSONObject().put("axis",key).put("value",(pos*32767/size).toInt().coerceIn(0,32767)))
            send("events",JSONArray().put(axis("x",e.x,v.width)).put(axis("y",e.y,v.height))
                .put(event("btn",JSONObject().put("button","left").put("down",down))))
            if(!down)v.parent.requestDisallowInterceptTouchEvent(false)
            true
        }
        c.row().apply{
            listOf("Top","Home","Back").forEachIndexed{i,label->
                action(label,if(i==1)Tone.Primary else Tone.Tonal){}.setOnTouchListener{v,e->
                    if(e.actionMasked in listOf(0,1,3)){
                        v.isPressed=e.actionMasked==0
                        val key=JSONObject().put("type","qcode").put("data",(i+1).toString())
                        send("events",JSONArray().put(event("key",JSONObject().put("key",key).put("down",v.isPressed))))
                    }
                    true
                }
            }
        }
        c.label("Hold Home for the power menu.",13).gravity=Gravity.CENTER
        val session=pageRoot.card()
        session.title("Watch status")
        summary=session.label("First boot may take several minutes.")
        session.row().apply{
            listOf("Battery","Heart rate","Steps").forEach{caption->
                val cell=column().apply{gravity=Gravity.CENTER}
                metrics+=cell.label("—",19,accent).apply{gravity=Gravity.CENTER;typeface=medium}
                cell.label(caption,12).apply{gravity=Gravity.CENTER;setPadding(0,0,0,dp(10))}
                addView(cell,LinearLayout.LayoutParams(0,-2,1f))
            }
        }
        session.row().apply{
            action("Wake",Tone.Primary){send("cmd","wake_gesture=1")}
            action("Restart"){confirm("Restart watch?","Temporary sessions will reset."){switch(mode)}}
            action("Close"){closeWatch()}
        }
        pageRoot.card().apply{
            title("Saved data")
            label("Saved watch keeps apps, settings and pairing. Stock setup and Modified are temporary.")
            action("Reset settings",Tone.Destructive){chooseReset()}
        }
    }
    private fun event(type:String,data:JSONObject)=JSONObject().put("type",type).put("data",data)
    private fun settings(container:LinearLayout,title:String,keys:List<String>){
        val c=container.card()
        c.title(title)
        if(title=="Sensors")c.row().apply{
            listOf("Rest","Walk","Run","Charge").forEachIndexed{i,label->action(label){preset(i)}}
        }
        c.label("Use 1 for on and 0 for off. Separate multiple values with commas.")
        c.row().apply{
            action("Read watch"){fill(keys)}
            action("Apply",Tone.Primary){applyFields(keys)}
        }
        var group=c
        val sections=mapOf("battery" to "Power & motion","heart_rate" to "Activity","pressure" to "Environment",
            "gps" to "Location","radio_power" to "Connection","bars" to "Signal","carrier" to "Carrier & SIM")
        for(k in keys){
            sections[k]?.let{group=container.card();group.title(it)}
            val s=when(k){
                "battery"->"Battery · %, charging, °C, mV"
                "gps"->"GPS · latitude, longitude, altitude, speed, fix"
                "orient"->"Orientation · azimuth, pitch, roll"
                "accel","mag","gyro"->k.uppercase()+" · X, Y, Z"
                else->k.replace('_',' ').replaceFirstChar{it.uppercase()}
            }
            fields[k]=group.entry(s)
        }
        container.action("Apply changes",Tone.Primary){applyFields(keys)}
    }
    private fun preset(index:Int){
        if(last.length()==0){toast("Wait for the watch to start");return}
        val changes=linkedMapOf<String,String>()
        changes["heart_rate"]=listOf("68","98","156","0")[index]
        changes["on_wrist"]=if(index==3)"0" else "1"
        changes["ppg_touch"]=changes.getValue("on_wrist")
        if(index==0)changes["battery"]="85,0,28.5,4050"
        if(index==3)changes["battery"]="42,1,33.5,4180"
        if(index in 1..2)changes["steps"]=if(index==1)"4250" else "9820"
        if(index!=3){
            changes["accel"]=listOf("0,0,9.81","1.2,-0.8,10.4","3.4,-2.6,13.2")[index]
            changes["gyro"]=listOf("0,0,0","0.35,-0.2,0.15","1.4,-1.1,0.8")[index]
            val gps=fields.getValue("gps").text.toString().split(',').toMutableList()
            if(gps.size==5){gps[3]=listOf("0","1.4","3.6")[index];changes["gps"]=gps.joinToString(",")}
        }
        changes.forEach{(key,value)->fields.getValue(key).setText(value)}
        applyFields(changes.keys.toList())
    }
    private fun fill(keys:Collection<String>){
        for(k in keys)if(last.has(k)){
            val a=last.optJSONArray(k)
            fields[k]?.setText(if(a!=null)(0 until a.length()).joinToString(","){a.get(it).toString()} else last.optString(k))
        }
    }
    private fun clean(e:EditText)=e.text.toString().trim().replace(';',' ').replace('|',' ')
    private fun applyFields(keys:List<String>){
        val cmd=keys.filter{fields[it]!!.text.isNotBlank()}.joinToString(";"){it+"="+clean(fields[it]!!)}
        if(cmd.isNotEmpty())send("cmd",cmd)
    }
    private fun radioPanel(){
        val container=panel()
        val c=container.card()
        c.title("Calls")
        caller=c.label("Idle",15,accent)
        val phone=c.entry("Phone number","+15550102")
        val who=c.entry("Caller name","Alex")
        c.action("Incoming call",Tone.Primary){send("cmd","call_incoming="+clean(phone)+"|"+clean(who))}
        c.row().apply{
            action("Answer"){send("cmd","call_answer=1")}
            action("Hold / resume"){send("cmd",if(last.optString("call_state")=="onHold")"call_resume=1" else "call_hold=1")}
            action("End",Tone.Destructive){send("cmd","call_hangup=1")}
        }
        val sms=container.card()
        sms.title("Messages")
        val msg=sms.entry("SMS text","Hello from W120L")
        sms.action("Send SMS",Tone.Primary){send("cmd","sms="+clean(phone)+"|"+clean(msg))}
        settings(container,"Radio & SIM",listOf("radio_power","data","sim","reg","net_type","bars","rssi","rsrp","carrier","mcc","mnc","imei","imsi","iccid","own_number"))
    }
    private fun companionPanel(){
        val container=panel()
        var c=container.card()
        c.title("Watch Manager")
        c.label("On the watch, open Find my phone, choose Connect and tap the arrow. Connect here and confirm the matching number on the watch.")
        pairing=c.label("Waiting for watch",17,accent)
        c.row().apply{action("Connect",Tone.Primary){send("connect")};action("Disconnect"){send("disconnect")}}
        c=container.card()
        c.title("Send to watch")
        progress=c.label("Choose local files up to 32 MiB. All transfers stay on this device.")
        c.row().apply{action("Contacts"){pick("contacts")};action("Calendar"){pick("calendar")}}
        c.row().apply{action("Install app"){pick("app")};action("Media"){pick("media")}}
        c.label("Contacts use CSV with name,phone,email columns. Calendar accepts ICS and VCS. Install trusted webOS IPKs or ZIPs in Modified or Saved mode.")
        c=container.card()
        c.title("Developer tools")
        c.action("Install sample Counter app"){confirm("Install Counter?","Requires Developer mode on the watch."){stage(null,"app")}}
        c.row().apply{
            action("Enable developer"){developer(true)}
            action("Disable developer"){developer(false)}
        }
        c=container.card()
        c.title("Watch properties")
        details=c.label("Connect to read watch details.")
    }
    private fun developer(enabled:Boolean)=confirm("Change developer mode?","This restarts the watch. Enabling allows unsigned web apps."){send(if(enabled)"enable" else "disable")}
    private fun confirm(title:String,note:String,ok:()->Unit){
        AlertDialog.Builder(this).setTitle(title).setMessage(note).setNegativeButton("Cancel",null).setPositiveButton("Continue"){_,_->ok()}.show()
    }
    private fun pick(op:String){
        pending=op
        startActivityForResult(Intent(Intent.ACTION_OPEN_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE).setType("*/*").putExtra(Intent.EXTRA_LOCAL_ONLY,true),7)
    }
    override fun onSaveInstanceState(out:Bundle){out.putString("pending",pending);super.onSaveInstanceState(out)}
    override fun onActivityResult(request:Int,result:Int,data:Intent?){
        super.onActivityResult(request,result,data)
        if(request!=7||result!=RESULT_OK)return
        val uri=data?.data?:return
        val op=pending
        val warning=when(op){
            "calendar"->"LG erases all current watch calendar events before import. A failed import could leave the watch calendar empty."
            "contacts"->"Repeated imports can duplicate contacts."
            "app"->"Only install trusted webOS apps. ZIPs require Developer mode."
            else->"Send this media file to the watch?"
        }
        confirm("Send to watch?",warning){stage(uri,op)}
    }
    private fun stage(uri:android.net.Uri?,op:String){
        progress.text="Reading file…"
        thread{
            try{
                val filename=if(uri==null)"Counter.zip" else contentResolver.query(uri,arrayOf(OpenableColumns.DISPLAY_NAME),null,null,null)?.use{if(it.moveToFirst())it.getString(0) else null}?:error("No filename")
                val name=filename.substringAfterLast('/').replace(Regex("[^\\p{L}\\p{N}. _()-]"),"_")
                require(name.isNotBlank() && name!="." && name!="..")
                val folder=File(base,"incoming").apply{mkdirs()}
                val dest=File(folder,name)
                val stream=if(uri==null)assets.open(filename) else contentResolver.openInputStream(uri)?:error("Cannot read file")
                try{
                    stream.use{input->dest.outputStream().use{out->
                        val buf=ByteArray(65536);var total=0
                        while(true){val n=input.read(buf);if(n<0)break;total+=n;require(total<=33554432){"File exceeds 32 MiB"};out.write(buf,0,n)}
                    }}
                    send(op,name)
                }catch(e:Exception){dest.delete();throw e}
            }catch(e:Exception){ui{progress.text=e.message}}
        }
    }
    private fun ui(f:()->Unit){runOnUiThread{if(!isDestroyed && !isFinishing)f()}}
    private fun toast(msg:String){Toast.makeText(this,msg,Toast.LENGTH_LONG).show()}
    private fun send(op:String,data:Any=""){
        val writer=pipe?:return
        val line=JSONObject().put("op",op).put("data",data).toString()
        queue.execute{runCatching{writer.write(line);writer.newLine();writer.flush()}}
    }
    private fun message(msg:JSONObject){
        msg.optString("status").takeIf{it.isNotEmpty()}?.let{status.text=it}
        if(msg.has("error")){progress.text=msg.getString("error");toast(progress.text.toString())}
        if(msg.has("pair")){
            pairing.text=msg.getString("pair")
            if(pairing.text.startsWith("Confirm "))toast(pairing.text.toString())
        }
        if(msg.has("transfer"))progress.text=msg.getString("transfer")
        if(msg.has("properties")){
            val props=msg.optJSONObject("properties")
            details.text=props?.keys()?.asSequence()?.joinToString("\n"){it+"  ·  "+props.optString(it)}?:""
        }
        msg.optJSONObject("state")?.let{
            val first=last.length()==0
            last=it
            if(first)fill(fields.keys)
            summary.text=listOf(it.optString("carrier"),it.optString("net_type")).filter{v->v.isNotBlank()}.joinToString(" · ")
            metrics[0].text=(it.optJSONArray("battery")?.optInt(0)?:0).toString()+"%"
            metrics[1].text=it.optInt("heart_rate").toString()+" bpm"
            metrics[2].text=it.optInt("steps").toString()
            caller.text=it.optString("call_state")+"    "+it.optString("call_number")
        }
    }
    private val refresh=object:Runnable{
        override fun run(){
            if(isDestroyed)return
            if(visible && page==0 && running){
                val file=File(base,"display")
                if(pixels==null && file.length()==823296L){
                    runCatching{FileInputStream(file).channel.use{pixels=it.map(FileChannel.MapMode.READ_ONLY,0,file.length())}}
                }
                pixels?.let{
                    it.order(ByteOrder.LITTLE_ENDIAN)
                    val n=it.getInt(0)
                    if(n!=seq && n!=0){
                        it.position(4096+(n and 1)*409600)
                        bitmap.copyPixelsFromBuffer(it)
                        if(it.getInt(0)==n){seq=n;screen.invalidate()}
                    }
                }
            }
            screen.postDelayed(this,if(visible && page==0)33L else 250L)
        }
    }
    private fun prepare(){
        val stock=File(base,"stock").apply{mkdirs()}
        val emmc=File(stock,"emmc.img")
        if(emmc.length()!=4294967296L){
            val temp=File(stock,"installing")
            temp.delete()
            require(stock.usableSpace>4294967296L+134217728L){"Free 4.2 GiB in internal storage and retry."}
            val digest=MessageDigest.getInstance("SHA-256")
            try{
                FileOutputStream(temp).use{out->
                    val buf=ByteArray(262144)
                    val chunks=assets.list("")!!.toSet()
                    for(i in 0..31){
                        if(closing)return
                        ui{status.text="Preparing watch storage   "+(i*100/32)+"%"}
                        // AGP converts .gz into a deflated, suffix-free APK entry.
                        // Direct SDK packaging may keep the original gzip stream.
                        val name="disk"+i.toString().padStart(2,'0')
                        val stream=if(name in chunks) assets.open(name,android.content.res.AssetManager.ACCESS_STREAMING)
                            else GZIPInputStream(assets.open("$name.gz"),65536)
                        stream.use{input->
                            while(true){
                                val n=input.read(buf)
                                if(n<0)break
                                digest.update(buf,0,n);out.write(buf,0,n)
                            }
                        }
                    }
                    out.fd.sync()
                }
                check(temp.length()==4294967296L && digest.digest().joinToString(""){"%02x".format(it)}=="61e064f642bb4be96e16d81ac19c197f7c84d4f51e6cd93a3688bbdef3930eda"){"Firmware integrity check failed"}
                check(temp.renameTo(emmc))
            }finally{temp.delete()}
        }
        for(n in assets.list("")!!){
            if(n.endsWith(".py") || n in listOf("zImage","dt_emu.dtb","python314.zip","english.qcow2","native-bt.qcow2")){
                val target=File(if(n.endsWith(".qcow2"))stock else base,n)
                val tmp=File(base,"copy.tmp")
                assets.open(n).use{input->tmp.outputStream().use{out->input.copyTo(out,262144)}}
                check(tmp.renameTo(target))
            }
        }
    }
    private var nextMode:String?=null
    private fun start(){
        if(running)return
        running=true;closing=false;seq=-1;pixels=null;last=JSONObject()
        modeButton.text=names[modes.indexOf(mode)]
        status.text="Starting watch…"
        bitmap.eraseColor(Color.BLACK);screen.invalidate()
        val reset=resetRequest
        resetRequest="none"
        pairing.text="Waiting for watch"
        progress.text="Choose local files up to 32 MiB."
        details.text=""
        summary.text="Starting watch…"
        metrics.forEach{it.text="—"}
        thread(name="Watch supervisor"){
            val log=File(base,"runtime.log")
            try{
                prepare()
                if(closing)return@thread
                val lib=applicationInfo.nativeLibraryDir
                val b=ProcessBuilder("$lib/libengine.so","-S","-B","-u","engine.py",mode,reset)
                b.directory(base);b.redirectError(log)
                b.environment().putAll(mapOf("WATCH_LIB" to lib,"LD_LIBRARY_PATH" to lib,"PYTHONHOME" to base.path,"PYTHONPATH" to "${base.path}/python314.zip:${base.path}","HOME" to base.path,"TMPDIR" to cacheDir.path,"PYTHONUTF8" to "1"))
                val process=b.start()
                pipe=process.outputStream.bufferedWriter()
                if(closing)send("quit")
                process.inputStream.bufferedReader().useLines{lines->
                    lines.forEach{line->runCatching{JSONObject(line)}.getOrNull()?.let{m->ui{message(m)}}}
                }
                val result=process.waitFor()
                if(result!=0)error("Exit $result · "+log.readText().trim().takeLast(280))
            }catch(e:Exception){ui{status.text="Startup failed · "+e.message}}
            finally{
                pipe=null;running=false
                ui{
                    val next=nextMode
                    nextMode=null
                    if(next!=null){
                        mode=next;start()
                    }else if(closing)finish()
                    else if(!status.text.startsWith("Startup failed"))status.text="Watch stopped · tap Restart"
                }
            }
        }
    }
    private fun chooseReset(){
        if(closing)return
        AlertDialog.Builder(this).setTitle("Reset settings")
            .setItems(arrayOf("Original factory settings · LG setup","Modified defaults · English, setup complete")){_,i->
                val target=if(i==0)"factory" else "modified"
                confirm("Erase saved watch?", "This permanently erases saved apps, settings, data and phone pairing. Any temporary session will close. "+
                    if(i==0)"The saved watch will restart at the original LG setup wizard." else "The saved watch will restart with English setup completed."){
                    resetRequest=target
                    show(0)
                    switch("save")
                }
            }.setNegativeButton("Cancel",null).show()
    }
    private fun selectMode(){
        AlertDialog.Builder(this).setTitle("Start a watch").setItems(arrayOf("Saved watch · keep changes","Stock setup · temporary","Modified English · temporary")){_,i->
            confirm(names[i],"Restart now? Any temporary session will be discarded."){switch(modes[i])}
        }.show()
    }
    private fun switch(next:String){
        if(closing)return
        if(!running){mode=next;start();return}
        nextMode=next;closing=true;status.text="Closing watch…";send("quit")
    }
    private fun closeWatch(){
        if(!running){finish();return}
        confirm("Close watch?",if(mode=="save")"Your saved watch will be retained." else "Temporary changes will be discarded."){
            closing=true;status.text="Closing watch…";send("quit")
        }
    }
    @Deprecated("Hardware back")
    override fun onBackPressed(){if(page!=0)show(0) else closeWatch()}
    override fun onStart(){super.onStart();visible=true;send("cont")}
    override fun onStop(){visible=false;if(!closing)send("stop");super.onStop()}
    override fun onDestroy(){
        closing=true;send("quit");screen.removeCallbacks(refresh);super.onDestroy()
    }
}
